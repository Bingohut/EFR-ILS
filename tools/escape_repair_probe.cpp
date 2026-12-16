// Matched partial-state correctness/feasibility diagnostic, not full solver A/B.
#include "Solution.hpp"
#include "SolutionValidation.hpp"
#include <chrono>
#include <fstream>
#include <memory>
#include <random>
#include <sstream>

static std::vector<std::pair<int,int>> edges(const Solution &s) {
    std::vector<std::pair<int,int>> out;
    for (const Route *r:s.routes) {
        const Node *n=r->head;
        do { out.emplace_back(n->id,n->next->id);n=n->next; } while(n!=r->head);
    }
    std::sort(out.begin(),out.end());return out;
}

int main(int argc,char **argv) {
    try {
        if(argc!=5) throw std::runtime_error("instance solution output_directory seed");
        Parameters p;p.dataset="WC";p.instance_file=argv[1];
        Random rng(std::stoi(argv[4]));Data data(&p);data.read();
        Solution::setContext(&rng,&p,&data);Route::setContext(&data);
        Solution source;
        std::ifstream file(argv[2]);std::string line;
        if(!file) throw std::runtime_error("source solution missing");
        while(std::getline(file,line)) if(line.find("Route ")==0) {
            auto *r=new Route(data.depot);Node *last=r->head;
            std::istringstream is(line.substr(line.find(':')+1));int id;
            while(is>>id) {auto *n=new Node(data.nodes.at(id));r->insert(last,n);last=n;}
            r->update();source.routes.push_back(r);
        }
        source.update();
        if(!SolutionValidation::completeFeasible(source,data)) throw std::runtime_error("bad source solution");
        std::mt19937 generator(std::stoi(argv[4]));
        std::ofstream out(std::string(argv[3])+"/rows.jsonl");
        int case_id=0;
        const int probe_size_menu[]={4,6,9,12};
        for(int k : probe_size_menu) for(int trial=0;trial<2;++trial) {
            const std::vector<int> take={k/2,k-k/2};
            std::vector<int> eligible;
            for(size_t i=0;i<source.routes.size();++i)
                if(source.routes[i]->size>=take[0]+2) eligible.push_back(static_cast<int>(i));
            if(eligible.size()<2) continue;
            std::shuffle(eligible.begin(),eligible.end(),generator);
            if(take[0]!=take[1]) {
                auto larger=std::find_if(eligible.begin(),eligible.end(),[&](int i){return source.routes[i]->size>=take[1]+2;});
                if(larger==eligible.end()) continue;
                const int big=*larger;
                const int small=eligible.front()==big ? eligible[1] : eligible.front();
                eligible[0]=small;eligible[1]=big;
            }
            std::vector<int> ids;
            for(int r=0;r<2;++r) {
                std::vector<int> all;
                Route *route=source.routes[eligible[r]];
                for(Node *n=route->head->next;n!=route->head;n=n->next) all.push_back(n->id);
                std::shuffle(all.begin(),all.end(),generator);
                ids.insert(ids.end(),all.begin(),all.begin()+take[r]);
            }
            for (size_t op = 0; op < kInsertArmMode.size(); ++op, ++case_id) for (int strict = 0; strict < 2; ++strict) {
                // Both repairs receive the same route state, customer order, mode and seed.
                Random local_rng(std::stoi(argv[4])+case_id);
                Solution::setContext(&local_rng,&p,&data);Route::setContext(&data);
                Solution work(source);std::vector<Node*> pool;
                for(int id:ids) {
                    bool found=false;
                    for(Route *r:work.routes) {
                        for(Node *n=r->head->next;n!=r->head;n=n->next) if(n->id==id) {
                            r->remove(n);pool.push_back(n);found=true;break;
                        }
                        if(found) break;
                    }
                    if(!found) throw std::runtime_error("missing removal node");
                }
                for(Route *r:work.routes) r->update();
                const auto partial=edges(work);
                FeasibleInsertionStats stats;bool completed=true;
                const auto start=std::chrono::steady_clock::now();
                Insertion insertion;
                if(strict) {
                    completed=insertion.reinsertFeasible(work.routes,pool,kInsertArmMode[op],
                        start+std::chrono::milliseconds(20),stats);
                    if(!completed && partial!=edges(work)) throw std::runtime_error("failed repair altered seed");
                } else {
                    completed=insertion.reinsert(work.routes,pool);
                }
                if(completed) work.update();
                const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
                const bool feasible=completed && work.nb_vehicle<=source.nb_vehicle &&
                    SolutionValidation::completeFeasible(work,data);
                if(strict && completed && !feasible) throw std::runtime_error("strict completion failed gate");
                const bool changed=feasible && edges(work)!=edges(source);
                std::string saved;
                if(feasible) {saved=std::string(argv[3])+"/"+std::to_string(case_id)+(strict?"_strict.txt":"_legacy.txt");work.write(saved);}
                out << "{\"case\":" << case_id << ",\"k\":" << k << ",\"trial\":" << trial
                    << ",\"insert\":" << op << ",\"strict\":" << strict << ",\"completed\":" << completed
                    << ",\"feasible\":" << feasible << ",\"changed\":" << changed
                    << ",\"bad_time\":" << (completed && !work.tw_feasible)
                    << ",\"bad_load\":" << (completed && !work.cap_feasible)
                    << ",\"outcome\":" << static_cast<int>(stats.outcome)
                    << ",\"expanded\":" << stats.expanded << ",\"backtracks\":" << stats.backtracks
                    << ",\"seconds\":" << seconds << ",\"ids\":[";
                for(size_t i=0;i<ids.size();++i) out << (i?",":"") << ids[i];
                out << "],\"file\":\"";
                // Serialize Windows path with escaped backslashes.
                for(char c:saved) { if(c=='\\') out << '\\';out << c; }
                out << "\"}\n";
                for(Node *n:pool) delete n;
            }
        }
        std::cout << "probe cases=" << case_id << std::endl;
    } catch(const std::exception &e) {std::cerr << e.what()<<std::endl;return 1;}
}
