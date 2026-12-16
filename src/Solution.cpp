#include "Solution.hpp"
#include "Searcher.hpp"
#include "Debug.hpp"
#include <memory>
#include <stdexcept>

#include <cerrno>
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif

Random *Solution::random = nullptr;
Parameters *Solution::params = nullptr;
Data *Solution::data = nullptr;

Solution::~Solution() {
    for (auto &route: routes) {
        delete route;
    }
    routes.clear();
}

Solution::Solution(const Solution &solution) {
    this->cost = solution.cost;
    this->total_cost = solution.total_cost;
    this->nb_vehicle = solution.nb_vehicle;
    this->tw_feasible = solution.tw_feasible;
    this->cap_feasible = solution.cap_feasible;
    this->feasible = solution.feasible;
    this->routes.resize(solution.routes.size(), nullptr);
    for (int i = 0; i < static_cast<int>(solution.routes.size()); ++i) {
        Route *route = new Route(*solution.routes[i]);
        this->routes[i] = route;
    }
}

void Solution::setContext(Random *_random, Parameters *_params, Data *_data) {
    Solution::random = _random;
    Solution::params = _params;
    Solution::data = _data;
    Insertion::setContext(_random, _data);
}

static bool insertionMeetsTimeWindows(const Data &data, const Node &anchor, const Node &inserted) {
    double departure = anchor.departure_time;
    int previous_id = anchor.id;
    const Node *stop = &inserted;
    while (true) {
        const double arrival = departure + data.time_distances[previous_id][stop->id];
        if (!(arrival <= stop->close_time)) return false;
        if (stop->id == 0) return true;
        const double wait = std::max(0.0, stop->open_time - arrival);
        departure = arrival + wait + stop->service_time;
        previous_id = stop->id;
        stop = stop == &inserted ? anchor.next : stop->next;
    }
}

bool Solution::RCRS(std::chrono::steady_clock::time_point deadline) {
    if (std::chrono::steady_clock::now() >= deadline) return false;

    double w1 = random->randomDouble(0, 1), w2 = random->randomDouble(0, 1);

    std::vector<std::unique_ptr<Node>> nodes;
    nodes.reserve(data->nb_customers);
    for (const auto &n : data->nodes) {
        if (n.id == 0) continue;
        nodes.push_back(std::make_unique<Node>(n));
    }

    auto route = new Route(data->depot);
    route->update();
    this->routes.emplace_back(route);

    while (!nodes.empty()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        double best_score = INF;
        int best_idx = -1;
        Node *best_pos = nullptr;
        double unrouted_sum_delivery = 0, unrouted_sum_pickup = 0;
        for (auto &node: nodes) {
            unrouted_sum_delivery += node->delivery;
            unrouted_sum_pickup += node->pickup;
        }

        static std::vector<Node*> route_nodes;
        route_nodes.assign(route->nodes.begin(), route->nodes.end());

        for (int i = 0; i < static_cast<int>(nodes.size()); ++i) {
            if (std::chrono::steady_clock::now() >= deadline) return false;
            Node *node = nodes[i].get();
            double unrouted_delivery = unrouted_sum_delivery - node->delivery;
            double unrouted_pickup = unrouted_sum_pickup - node->pickup;
            
            static std::vector<std::pair<int, Node*>> scan_order;
            scan_order.clear();
            scan_order.reserve(route->size);
            {
                Node *pp = route->head;
                for (int jj = 0; jj < route->size; ++jj) {
                    scan_order.emplace_back(jj, pp);
                    pp = pp->next;
                }
            }
            for (auto &slot : scan_order) {
                if (std::chrono::steady_clock::now() >= deadline) return false;
                int j = slot.first;
                Node *p = slot.second;

                double dist2 = data->distances[p->id][node->id], dist3 = data->distances[node->id][p->next->id];
                double time_dist2 = data->time_distances[p->id][node->id], time_dist3 = data->time_distances[node->id][p->next->id];
                EvalElem ee1 = EvalElem(route, 0, j), ee2 = EvalElem(route, j+1, route->size), ee3 = EvalElem(node);
                EvalElem ee = ee1.add(ee3, dist2, time_dist2).add(ee2, dist3, time_dist3);
                
                if (!(ee.reverse_time < PRECISION && capacityFeasible(ee.max_load, data->capacity))) {
                    continue;
                }
                
                double cost_delta = ee.cost - route->cost;

                static std::vector<Node*> tmp_route_nodes;
                tmp_route_nodes.assign(route_nodes.begin(), route_nodes.end());
                tmp_route_nodes.insert(tmp_route_nodes.begin() + j + 1, node);
                static std::vector<double> rd, rp, cd, cp, load;
                rd.assign(route->size + 1, 0);
                rp.assign(route->size + 1, 0);
                cd.assign(route->size + 1, 0);
                cp.assign(route->size + 1, 0);
                load.assign(route->size + 1, 0);
                double delivery_sum = route->head->load + node->delivery;

                for (int l = 0; l < route->size + 1; ++l) {
                    if (l == 0) {
                        load[l] = delivery_sum;
                        rd[l] = data->capacity - load[l];
                        cd[l] = data->distances[tmp_route_nodes[l]->id][tmp_route_nodes[(l+1) % (tmp_route_nodes.size())]->id];
                    } else {
                        load[l] = load[l - 1] - tmp_route_nodes[l]->delivery + tmp_route_nodes[l]->pickup;
                        rd[l] = data->capacity - std::max(load[l], load[l - 1]);
                        cd[l] = cd[l-1] + data->distances[tmp_route_nodes[l]->id][tmp_route_nodes[(l+1) % (tmp_route_nodes.size())]->id];
                    }
                }

                for (int l = route->size; l >= 0; --l) {
                    if (l == route->size) {
                        rp[l] = data->capacity - load[l];
                        cp[l] = data->distances[tmp_route_nodes[l]->id][tmp_route_nodes[(l+1) % (tmp_route_nodes.size())]->id];
                    } else {
                        rp[l] = data->capacity - std::max(load[l], load[l + 1]);
                        cp[l] = cp[l+1] + data->distances[tmp_route_nodes[l]->id][tmp_route_nodes[(l+1) % (tmp_route_nodes.size())]->id];
                    }
                }

                double rd_sum = 0, cd_sum = 0, rp_sum = 0, cp_sum = 0;
                for (int l = 0; l < route->size + 1; ++l) {
                    rd_sum += rd[l] * cd[l];
                    cd_sum += cd[l];
                    rp_sum += rp[l] * cp[l];
                    cp_sum += cp[l];
                }

                double rdt = cd_sum > PRECISION ? rd_sum / cd_sum : data->capacity;
                double rpt = cp_sum > PRECISION ? rp_sum / cp_sum : data->capacity;
                double tc = (data->delivery_sum > PRECISION ? unrouted_delivery / data->delivery_sum : 0.0) * (1 - rdt / data->capacity);
                if (data->pickup_sum > PRECISION)
                    tc += (unrouted_pickup / data->pickup_sum) * (1 - rpt / data->capacity);
                
                double rs = data->distances[0][node->id] + data->distances[node->id][0];
                double score = cost_delta + w1 * tc * data->std_dist_delta + w2 * (-rs);
                // The segment estimate screens candidates; check the exact forward schedule
                // before choosing a landing, including the return to the depot.
                if (score < best_score && insertionMeetsTimeWindows(*data, *p, *node)) {
                    best_score = score;
                    best_idx = i;
                    best_pos = p;
                }
            }
        }
        if (std::chrono::steady_clock::now() >= deadline) return false;
        if (best_pos == nullptr) {
            if (route->size == 1) {
                throw std::runtime_error("No feasible singleton insertion during construction");
            }
            
            route = new Route(data->depot);
            route->update();
            this->routes.emplace_back(route);

        } else {
            
            route->insert(best_pos, nodes[best_idx].release());
            route->update();
            nodes.erase(nodes.begin() + best_idx);
        }
    }
    
    update();
    return true;
}

void Solution::decreaseRoute() {
    if (routes.size() <= 1 || Searcher::deadlinePassed()) return;

    auto routeUrgency = [](const Route *route) {
        double urgency = 0;
        int customers = 0;
        for (Node *node = route->head->next; node != route->head; node = node->next) {
            urgency += 1.0 / std::max(node->close_time - node->open_time, 1.0);
            customers++;
        }
        return customers == 0 ? 0.0 : urgency / customers;
    };
    auto routePriority = [&](const Route *route) {
        const double load_vacancy = data->capacity > PRECISION
            ? 1.0 - std::min(route->max_load / data->capacity, 1.0) : 0.0;
        return route->size - 1.0 - 2.0 * load_vacancy + 100.0 * routeUrgency(route);
    };

    std::vector<Route*> candidates = routes;
    std::sort(candidates.begin(), candidates.end(), [&](Route *a, Route *b) {
        return routePriority(a) < routePriority(b);
    });
    const int candidate_count = std::min<int>(params->decrease_route_candidates, candidates.size());
    candidates.resize(candidate_count);

    std::vector<int> candidate_indices;
    candidate_indices.reserve(candidates.size());
    for (Route *candidate : candidates) {
        candidate_indices.push_back(static_cast<int>(
            std::find(routes.begin(), routes.end(), candidate) - routes.begin()));
    }

    auto repairScore = [&](const Solution *solution) {
        double score = solution->total_cost;
        for (const Route *route : solution->routes) {
            score += 1000.0 * data->dist_time_ratio * route->reverse_time;
            score += 1000.0 * data->std_dist_delta * route->overload / data->capacity;
        }
        return score;
    };

    std::unique_ptr<Solution> best;
    auto consider = [&](std::unique_ptr<Solution> candidate) {
        candidate->update();
        if (best == nullptr ||
            (candidate->feasible && !best->feasible) ||
            (candidate->feasible == best->feasible &&
             (candidate->feasible ? candidate->total_cost < best->total_cost - PRECISION
                                  : repairScore(candidate.get()) < repairScore(best.get()) - PRECISION))) {
            best = std::move(candidate);
        }
    };

    for (size_t i = 0; i < candidates.size() && !Searcher::deadlinePassed(); ++i) {
        auto candidate = std::make_unique<Solution>(*this);
        std::unique_ptr<Route> removed(candidate->routes[candidate_indices[i]]);
        candidate->routes.erase(candidate->routes.begin() + candidate_indices[i]);
        std::vector<Node*> nodes;
        for (Node *node = removed->head->next; node != removed->head; node = node->next)
            nodes.emplace_back(new Node(*node));
        if (!insertor.reinsert(candidate->routes, nodes, Searcher::deadline())) {
            for (Node *node : nodes) delete node;
            break;
        }
        consider(std::move(candidate));
    }

    if (best != nullptr) {
        for (Route *route : routes) delete route;
        routes = std::move(best->routes);
        best->routes.clear();
        nb_vehicle = best->nb_vehicle;
        cost = best->cost;
        total_cost = best->total_cost;
        tw_feasible = best->tw_feasible;
        cap_feasible = best->cap_feasible;
        feasible = best->feasible;
    }
}

void Solution::update() {
    
    for (auto it = routes.begin(); it != routes.end();) {
        if ((*it)->removed) {
            delete *it;
            it = routes.erase(it);
        } else {
            ++it;
        }
    }

    nb_vehicle = routes.size();

    cost = 0;
    tw_feasible = true;
    cap_feasible = true;
    for (auto &route : this->routes) {
        tw_feasible &= route->tw_feasible;
        cap_feasible &= route->cap_feasible;
        cost += route->cost;
    }
    feasible = tw_feasible && cap_feasible;

    total_cost = cost + nb_vehicle * data->dispatch_cost;

    EFR_ILS_ASSERT(nb_vehicle >= 0);
    EFR_ILS_ASSERT(nb_vehicle == static_cast<int>(routes.size()));
    EFR_ILS_ASSERT(cost >= 0.0);
    EFR_ILS_ASSERT(feasible == (tw_feasible && cap_feasible));
    EFR_ILS_ASSERT(total_cost == cost + nb_vehicle * data->dispatch_cost);
}

bool Solution::betterThan(const Solution *solution) const {
    if (!feasible) return false;
    if (solution == nullptr || !solution->feasible) return true;

    const bool within_limit = nb_vehicle <= data->max_vehicles;
    const bool other_within_limit = solution->nb_vehicle <= data->max_vehicles;
    if (within_limit != other_within_limit) return within_limit;
    // Allow compression to improve temporary seeds above the fleet limit.
    if (!within_limit && nb_vehicle != solution->nb_vehicle)
        return nb_vehicle < solution->nb_vehicle;
    return total_cost < solution->total_cost - PRECISION;
}

bool Solution::sameRouting(const Solution &other) const {
    if (routes.size() != other.routes.size()) return false;

    auto sortedRoutes = [](const Solution &solution) {
        std::vector<std::vector<int>> sequences;
        sequences.reserve(solution.routes.size());
        for (const Route *route : solution.routes) {
            auto &sequence = sequences.emplace_back();
            for (const Node *node = route->head->next; node != route->head; node = node->next)
                sequence.push_back(node->id);
        }
        std::sort(sequences.begin(), sequences.end());
        return sequences;
    };
    return sortedRoutes(*this) == sortedRoutes(other);
}

void Solution::write(const std::string &path) const {
    std::ofstream out(path);
    if (!out) throw std::runtime_error("Cannot open solution output: " + path);
    out << std::setprecision(17) << "NV: " << nb_vehicle << " TD: " << cost
        << " TC: " << total_cost << '\n';
    int id = 1;
    for (const Route *route : routes) {
        out << "Route " << id++ << ": ";
        for (const Node *node = route->head->next; node != route->head; node = node->next)
            out << node->id << ' ';
        out << '\n';
    }
    if (!out) throw std::runtime_error("Cannot write solution output: " + path);
}

void Solution::twoOptIntra(Route* &route, Node *first, Node *last) {

    if (first == nullptr || last == nullptr || first == last) return;
    Node *lo = first, *hi = last;
    while (lo != hi && lo->prev != hi) {
        std::swap(static_cast<DataNode&>(*lo), static_cast<DataNode&>(*hi));
        lo = lo->next;
        hi = hi->prev;
    }
    route->update();
    update();
}

void Solution::relocate(Route* &r1, Route* &r2, SuperNode &node1, Node *node2) {
    bool flag1 = false;
    if (r2) {
        
        r1->remove(node1);
        r2->insert(node2, node2->next, node1);
        r1->update();
        r2->update();
        if (r1->removed) {
            flag1 = true;
        }
    } else {
        
        r1->remove(node1);
        r1->insert(node2, node2->next, node1);
        r1->update();
        if (r1->removed) {
            flag1 = true;
        }
    }
    update();
    if (flag1) {
        r1 = nullptr;
    }
}

void Solution::swap(Route* &r1, Route* &r2, SuperNode &node1, SuperNode &node2) {
    Node *prev1 = node1.prev, *prev2 = node2.prev;
    Node *next1 = node1.next, *next2 = node2.next;
    if (r2) {
        r1->remove(node1);
        r2->remove(node2);
        r1->insert(prev1, next1, node2);
        r2->insert(prev2, next2, node1);
        r1->update();
        r2->update();
    } else {
        r1->remove(node1);
        r1->remove(node2);
        r1->insert(prev1, next1, node2);
        r1->insert(prev2, next2, node1);
        r1->update();
    }
    update();
}

void Solution::twoOptStar(Route* &r1, Route* &r2, Node *node1, Node *node2) {
    bool flag1 = false, flag2 = false;
    Node* next1 = node1->next, *next2 = node2->next;
    Node* last1 = r1->head->prev, *last2 = r2->head->prev;
    if (node1 == last1) {
        node2->next = r2->head;
        r2->head->prev = node2;
    } else {
        node2->next = next1;
        next1->prev = node2;
        last1->next = r2->head;
        r2->head->prev = last1;
    }
    if (node2 == last2) {
        node1->next = r1->head;
        r1->head->prev = node1;
    } else {
        node1->next = next2;
        next2->prev = node1;
        last2->next = r1->head;
        r1->head->prev = last2;
    }
    r1->update();
    r2->update();
    if (r1->removed) {
        flag1 = true;
    }
    if (r2->removed) {
        flag2 = true;
    }
    update();
    if (flag1) {
        r1 = nullptr;
    }
    if (flag2) {
        r2 = nullptr;
    }
}
