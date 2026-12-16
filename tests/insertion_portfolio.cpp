#include "Insertion.hpp"
#include "Solution.hpp"
#include "SolutionValidation.hpp"
#include <iostream>
#include <stdexcept>

static void require(bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
}

static Route *makeRoute(Data &data, int id) {
    Route *route = new Route(data.depot);
    route->insert(route->head, new Node(data.nodes[id]));
    route->update();
    return route;
}

// Customer 3's cheapest feasible insertion costs 10, below customer 4's 12.
// True Best therefore inserts customer 3 first regardless of seed; position
// Regret-2 instead chooses customer 4 first.
static void checkRepair(InsertMode mode, bool strict, int seed,
                        double expected_cost, const std::vector<int> &expected_route) {
    Parameters params;
    Random rng(seed);
    Data data(&params);
    data.nb_customers = 4;
    data.capacity = 10;
    data.dispatch_cost = 2000;
    data.delivery_sum = 4;
    data.dist_time_ratio = 1;
    data.std_dist_delta = 1;
    data.symmetric = false;
    data.nodes = {DataNode(0,0,0,0,0,0,1000,0),
                  DataNode(1,0,0,1,0,0,1000,0),
                  DataNode(2,0,0,1,0,0,1000,0),
                  DataNode(3,0,0,1,0,0,1000,0),
                  DataNode(4,0,0,1,0,0,1000,0)};
    data.depot = data.nodes.front();
    data.distances.resize(5);
    data.time_distances.resize(5);
    const double costs[5][5] = {
        {0,100,100,50,50}, {100,0,100,61,80},
        {100,100,0,151,110}, {50,60,150,0,100}, {50,62,100,100,0}};
    for (int i=0;i<5;++i) for (int j=0;j<5;++j)
        data.distances[i][j] = costs[i][j];
    Solution::setContext(&rng,&params,&data);
    Route::setContext(&data);
    Solution solution;
    solution.routes.push_back(makeRoute(data,1));
    solution.routes.push_back(makeRoute(data,2));
    solution.update();
    std::vector<Node*> pending{new Node(data.nodes[3]),new Node(data.nodes[4])};
    if (strict) {
        Insertion insertion;
        FeasibleInsertionStats stats;
        const bool done = insertion.reinsertFeasible(solution.routes,pending,mode,
            std::chrono::steady_clock::now()+std::chrono::seconds(2),stats,
            false);
        if (!done) for (Node *node:pending) delete node;
        require(done,"strict insertion failed on a feasible ordering fixture");
        solution.update();
    } else {
        Insertion insertion;
        require(insertion.reinsert(solution.routes, pending), "unbounded repair did not finish");
        solution.update();
    }
    require(pending.empty(),"repair left customers detached");
    require(SolutionValidation::completeFeasible(solution,data),"repair returned an invalid complete solution");
    require(std::abs(solution.cost-expected_cost)<1e-9,"repair used the removed customer-order rule");
    std::vector<int> actual;
    const Route *route=solution.routes.front();
    for (Node *node=route->head->next;node!=route->head;node=node->next) actual.push_back(node->id);
    require(actual==expected_route,"unexpected insertion order or landing");
}

// Customer 2 is urgent and cheapest before customer 1. That placement makes
// customer 3 infeasible at every position. DFS must undo it, place 2 after 1,
// then insert 3 before 1. Greedy repair cannot complete the same fragment.
static void checkRepairLimits(bool expired) {
    Parameters params;
    require(params.escape_repair_ms==8,"unexpected default escape repair limits");
    Random rng(186544);
    Data data(&params);
    data.nb_customers=3; data.capacity=10; data.dispatch_cost=300;
    data.delivery_sum=3; data.dist_time_ratio=1; data.std_dist_delta=1;
    data.symmetric=false;
    data.nodes={DataNode(0,0,0,0,0,0,1000,0),DataNode(1,1,0,1,0,0,1000,0),
                DataNode(2,2,0,1,0,0,15,0),DataNode(3,3,0,1,0,0,20,0)};
    data.depot=data.nodes.front();data.distances.resize(4);data.time_distances.resize(4);
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)
        data.distances[i][j]=data.time_distances[i][j]=(i==j?0:1);
    data.distances[1][2]=data.distances[2][0]=3;
    data.time_distances[3][2]=data.time_distances[2][3]=data.time_distances[1][3]=100;
    Solution::setContext(&rng,&params,&data);Route::setContext(&data);
    Solution solution;
    solution.routes.push_back(makeRoute(data,1));solution.update();
    const double before=solution.cost;
    std::vector<Node*> pending{new Node(data.nodes[2]),new Node(data.nodes[3])};
    FeasibleInsertionStats statistics;
    Insertion insertion;
    const auto deadline=std::chrono::steady_clock::now()
        +std::chrono::milliseconds(expired?-1:params.escape_repair_ms);
    const bool ok=insertion.reinsertFeasible(solution.routes,pending,InsertMode::Urgency,
        deadline,statistics);
    if(!ok)for(Node *node:pending)delete node;
    if(expired) {
        require(!ok && statistics.outcome==FeasibleInsertionStats::Deadline,
                "zero count cap bypassed the deadline");
    } else {
        require(ok && pending.empty() && statistics.backtracks>0 && statistics.expanded>1,
                "uncapped DFS did not backtrack into a feasible completion");
        solution.update();
        require(SolutionValidation::completeFeasible(solution,data),"DFS returned an invalid full solution");
        std::vector<int> ids;
        for(Node *n=solution.routes[0]->head->next;n!=solution.routes[0]->head;n=n->next)ids.push_back(n->id);
        require(ids==std::vector<int>({3,1,2}),"DFS did not reach the alternative landing");
    }
    if(!ok) {
        const Route *r=solution.routes.front();
        require(pending.size()==2 && r->size==2 && r->head->next->id==1
                && r->head->next->next==r->head && std::abs(r->cost-before)<1e-9,
                "failed or timed-out repair did not restore the original route");
    }
}

static void checkRegretWithDeferredCustomer() {
    Parameters params;
    Random rng(1);
    Data data(&params);
    data.nb_customers = 2;
    data.capacity = 10;
    data.nodes = {DataNode(0,0,0,0,0,0,100,0),
                  DataNode(1,0,0,0,0,0,10,0),
                  DataNode(2,0,0,0,0,0,10,0)};
    data.depot = data.nodes.front();
    data.distances.resize(3);
    data.time_distances.resize(3);
    data.time_distances[0][1] = 20;
    data.time_distances[0][2] = data.time_distances[2][1] = 1;
    Solution::setContext(&rng, &params, &data);
    Route::setContext(&data);

    Solution solution;
    solution.routes.push_back(new Route(data.depot));
    solution.routes.front()->update();
    std::vector<Node *> pending{new Node(data.nodes[1]), new Node(data.nodes[2])};
    Insertion insertion;
    FeasibleInsertionStats stats;
    const bool done = insertion.reinsertFeasible(solution.routes, pending, InsertMode::Regret,
        std::chrono::steady_clock::now() + std::chrono::seconds(1), stats);
    for (Node *node : pending) delete node;
    solution.update();
    require(done && SolutionValidation::completeFeasible(solution, data),
            "Regret abandoned a customer whose feasible position opened after another insertion");
}

int main() {
    try {
        checkRegretWithDeferredCustomer();
        // The greedy reinsert is regret-only; the mode-keyed orderings live
        // in reinsertFeasible (strict legs below).
        checkRepair(InsertMode::Regret,false,1,423,{4,1,3});
        checkRepair(InsertMode::Regret,true,1,423,{4,1,3});
        // Best chooses the global minimum-increment customer independent of seed.
        checkRepair(InsertMode::Best,true,1,440,{3,1,4});
        checkRepair(InsertMode::Best,true,2,440,{3,1,4});
    checkRepairLimits(false);
    checkRepairLimits(true);
        std::cout << "PASS: insertion ordering, feasible DFS backtracking, uncapped counts and deadline rollback\n";
    } catch (const std::exception &e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
