#include "Insertion.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <functional>
#include <limits>

Random *Insertion::random = nullptr;
Data *Insertion::data = nullptr;

struct Cand { int route; int pos; Node *node; };

static constexpr double PI = 3.14159265358979323846;

static void flattenCandidates(std::vector<Route*> &routes, std::vector<Cand> &out) {
    out.clear();
    for (int j = 0; j < (int) routes.size(); ++j) {
        Node *p = routes[j]->head;
        for (int k = 0; k < routes[j]->size; ++k) {
            out.push_back(Cand{j, k, p});
            p = p->next;
        }
    }
}

static double landingScore(Data *data, const std::vector<Route*> &routes, const Cand &c, Node *node) {
    Route *route = routes[c.route];
    const int k = c.pos;
    Node *p = c.node;
    const double dist2 = data->distances[p->id][node->id];
    const double dist3 = data->distances[node->id][p->next->id];
    const double time_dist2 = data->time_distances[p->id][node->id];
    const double time_dist3 = data->time_distances[node->id][p->next->id];
    EvalElem ee1 = EvalElem(route, 0, k), ee2 = EvalElem(route, k + 1, route->size), ee3 = EvalElem(node);
    EvalElem ee = ee1.add(ee3, dist2, time_dist2).add(ee2, dist3, time_dist3);
    const double cost_delta = ee.cost - route->cost;
    const double twp_delta = ee.reverse_time - route->reverse_time;
    const double ccp_delta = capacityOverload(ee.max_load, data->capacity) - route->overload;
    const double w1 = 1000, w2 = 1000;
    return cost_delta + w1 * twp_delta * data->dist_time_ratio
         + w2 * ccp_delta / data->capacity * data->std_dist_delta;
}

void Insertion::setContext(Random *_random, Data *_data) {
    Insertion::random = _random;
    Insertion::data = _data;
}

bool Insertion::reinsert(std::vector<Route*> &routes, std::vector<Node *> &nodes,
                          std::chrono::steady_clock::time_point deadline) {
    // Greedy regret-2 repair for the fleet-descent candidate: infeasible
    // landings allowed.

    if (routes.empty() && !nodes.empty()) {
        auto route = new Route(data->depot);
        route->update();
        routes.emplace_back(route);
    }
    std::vector<Cand> all;
    while (!nodes.empty()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        flattenCandidates(routes, all);
        int pick = 0;
        const Cand *choice = nullptr;
        // Compare individual positions, including positions on the same route.
        double best_regret = -INF;
        for (int i = 0; i < (int) nodes.size(); ++i) {
            if (std::chrono::steady_clock::now() >= deadline) return false;
            double best = std::numeric_limits<double>::infinity();
            double second = best;
            const Cand *best_landing = nullptr;
            for (const Cand &c : all) {
                const double score = landingScore(data, routes, c, nodes[i]);
                if (score < best) {
                    second = best;
                    best = score;
                    best_landing = &c;
                } else if (score < second) {
                    second = score;
                }
            }
            const double regret = all.size() >= 2 ? second - best : INF/2;
            if (i == 0 || regret > best_regret) {
                best_regret = std::max(best_regret, regret);
                pick = i;
                choice = best < INF ? best_landing : nullptr;
            }
        }

        if (choice == nullptr)
            throw std::runtime_error("[ERROR] insertion found no evaluable landing");

        if (std::chrono::steady_clock::now() >= deadline) return false;
        Route *route = routes[choice->route];
        route->insert(choice->node, nodes[pick]);
        route->update();
        nodes.erase(nodes.begin() + pick);
    }
    return true;
}

bool Insertion::reinsertFeasible(std::vector<Route*> &routes, std::vector<Node*> &nodes,
        InsertMode mode, std::chrono::steady_clock::time_point deadline,
        FeasibleInsertionStats &stats, bool diversify) {
    stats = FeasibleInsertionStats{};
    std::vector<bool> placed(nodes.size(), false);
    struct Landing { Cand c; double delta, preference; };
    bool stopped = false;
    auto expired = [&]() {
        if (std::chrono::steady_clock::now() >= deadline) {
            stats.outcome = FeasibleInsertionStats::Deadline; stopped = true; return true;
        }
        return stopped;
    };
    auto landings = [&](Node *node) {
        std::vector<Landing> result;
        for (int r = 0; r < static_cast<int>(routes.size()); ++r) {
            Route *route = routes[r];
            Node *anchor = route->head;
            for (int pos = 0; pos < route->size; ++pos, anchor = anchor->next) {
                if (expired()) return result;
                EvalElem left(route, 0, pos), right(route, pos+1, route->size), mid(node);
                EvalElem eval = left.add(mid, data->distances[anchor->id][node->id],
                    data->time_distances[anchor->id][node->id]).add(right,
                    data->distances[node->id][anchor->next->id],
                    data->time_distances[node->id][anchor->next->id]);
                // Match Route::update's feasibility rules; final coverage gate remains.
                const bool time_ok = eval.reverse_time <= 0.0;
                const bool load_ok = capacityFeasible(eval.max_load, data->capacity);
                if (!time_ok || !load_ok) continue;
                const double delta = eval.cost-route->cost;
                double preference = delta;
                if (mode == InsertMode::Nearest || mode == InsertMode::Farthest) {
                    preference = data->distances[anchor->id][node->id];
                    if (mode == InsertMode::Farthest) preference = -preference;
                } else if (mode == InsertMode::Sweep && data->has_coordinates) {
                    const double a=std::atan2(node->y-data->depot.y,node->x-data->depot.x);
                    const double b=std::atan2(anchor->y-data->depot.y,anchor->x-data->depot.x);
                    preference=std::abs(a-b);
                    if (preference>PI) preference=2*PI-preference;
                } else if (mode == InsertMode::Capacity) preference=route->max_load;
                result.push_back({Cand{r,pos,anchor},delta,preference});
            }
        }
        std::stable_sort(result.begin(),result.end(),[&](const Landing &a,const Landing &b) {
            const bool geometric=mode==InsertMode::Nearest || mode==InsertMode::Farthest ||
                (mode==InsertMode::Sweep && data->has_coordinates);
            if (geometric && (a.c.node->id==0)!=(b.c.node->id==0)) return a.c.node->id!=0;
            if (a.preference!=b.preference) return a.preference<b.preference;
            return a.delta<b.delta;
        });
        return result;
    };
    auto diversifyLandings = [&](std::vector<Landing> &choices) {
        // Rotate one of the first three landings to the front to diversify DFS.
        if (diversify && choices.size() > 1) {
            const int top = std::min<int>(3, static_cast<int>(choices.size()));
            std::rotate(choices.begin(), choices.begin() + random->randomInt(top), choices.begin() + top);
        }
    };
    std::function<bool(size_t)> dfs = [&](size_t remaining) {
        if (expired()) return false;
        if (remaining == 0) {
            for (const Route *r : routes) if (!r->tw_feasible || !r->cap_feasible) return false;
            stats.outcome=FeasibleInsertionStats::Complete; return true;
        }
        int pick=-1;
        std::vector<Landing> choices;
        if (mode==InsertMode::Regret) {
            double largest=-INF;
            for (size_t i=0;i<nodes.size();++i) if (!placed[i]) {
                auto options=landings(nodes[i]);
                if (stopped) return false;
                if (options.empty()) continue;
                // Regret landings are ordered by delta until the randomized rotation.
                const double regret=options.size()<2 ? INF/2 : options[1].delta-options[0].delta;
                diversifyLandings(options);
                if (pick<0 || regret>largest) { pick=static_cast<int>(i);largest=regret;choices=std::move(options); }
            }
        } else if (mode==InsertMode::Best) {
            // Best selects the customer whose cheapest feasible landing is
            // globally cheapest across all pending customers.
            double best_delta=INF;
            for (size_t i=0;i<nodes.size();++i) if (!placed[i]) {
                auto options=landings(nodes[i]);
                if (stopped) return false;
                if (!options.empty() && options.front().delta<best_delta) {
                    best_delta=options.front().delta;
                    pick=static_cast<int>(i);
                    choices=std::move(options);
                }
            }
            diversifyLandings(choices);
        } else {
            std::vector<int> pending;
            for (size_t i=0;i<nodes.size();++i) if (!placed[i]) pending.push_back(static_cast<int>(i));
            pick=pending.front();
            if (mode==InsertMode::Urgency) {
                for (int i:pending) if (nodes[i]->close_time<nodes[pick]->close_time) pick=i;
            }
            choices=landings(nodes[pick]);
            if (stopped) return false;
            diversifyLandings(choices);
        }
        if (choices.empty()) return false;
        Node *node=nodes[pick];
        for (int ci=0;ci<static_cast<int>(choices.size());++ci) {
            const auto &choice=choices[ci];
            if (expired()) return false;
            ++stats.expanded;
            Route *route=routes[choice.c.route];
            route->insert(choice.c.node,node);placed[pick]=true;
            try {
                route->update();
                if (route->tw_feasible && route->cap_feasible && dfs(remaining-1)) return true;
            } catch (...) {
                route->remove(node);route->update();placed[pick]=false;throw;
            }
            route->remove(node);route->update();placed[pick]=false;
            ++stats.backtracks;
            if (stopped) return false;
        }
        return false;
    };
    if (!dfs(nodes.size())) return false;
    nodes.clear();
    return true;
}
