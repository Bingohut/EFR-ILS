#include "EjectionPool.hpp"
#include "Parameters.hpp"
#include "Searcher.hpp"
#include "Debug.hpp"

#include <algorithm>
#include <climits>
#include <memory>

Random *EjectionPool::random = nullptr;
Parameters *EjectionPool::params = nullptr;
Data *EjectionPool::data = nullptr;

void EjectionPool::setContext(Random *_random, Parameters *_params, Data *_data) {
    random = _random;
    params = _params;
    data = _data;
}

bool EjectionPool::validate(const Solution *work) const {
    if (work == nullptr || work->nb_vehicle != static_cast<int>(work->routes.size())) return false;
    const int n = data->nb_customers;
    std::vector<int> seen(n + 1, 0);
    int total = 0;
    for (const Route *route : work->routes) {
        if (route == nullptr || route->removed || route->head == nullptr ||
            route->head->next == route->head || route->size < 2) return false;
        if (!route->tw_feasible || !route->cap_feasible) return false;
        for (Node *node = route->head->next; node != route->head; node = node->next) {
            if (node == nullptr || node->next == nullptr || node->prev == nullptr ||
                node->next->prev != node || node->prev->next != node) return false;
            if (node->id <= 0 || node->id > n || seen[node->id]++) return false;
            total++;
        }
    }
    return total == n;
}

bool EjectionPool::evalSequence(const std::vector<int> &seq, bool stop_on_late,
                                double &tw, double &ovl, double &cost) {
    const DataNode &dep = data->depot;
    double t = data->depotDepartureTime(), c = 0.0, w = 0.0;

    double load = 0.0;
    for (int id : seq) load += data->nodes[id].delivery;
    double max_load = load;
    int prev = 0;
    for (int id : seq) {
        const DataNode &nd = data->nodes[id];
        const double arrive = t + data->time_distances[prev][id];
        c += data->distances[prev][id];
        load = load - nd.delivery + nd.pickup;
        if (load > max_load) max_load = load;
        double wait = 0.0, reverse = 0.0;
        if (arrive <= nd.close_time) wait = std::max(0.0, nd.open_time - arrive);
        else reverse = arrive - nd.close_time;
        const double start = arrive + wait - reverse;
        t = start + nd.service_time;
        w += reverse;
        if (stop_on_late && reverse > 0.0) { tw = INF; ovl = 0.0; cost = 0.0; return false; }
        prev = id;
    }
    const double back = t + data->time_distances[prev][0];
    c += data->distances[prev][0];
    if (back > dep.close_time) w += back - dep.close_time;
    tw = w;
    ovl = capacityOverload(max_load, data->capacity);
    cost = c;
    return w <= 0.0 && ovl == 0.0;
}


Solution *EjectionPool::searchWithFailureRecovery(const Solution *seed, Searcher *searcher,
    std::chrono::steady_clock::time_point deadline, int campaign,
    double recovery_start_gap, long long max_steps,
    const Solution *recovery_reference, bool recover_failed_campaign,
    bool distance_basis) {

    const int n = data->nb_customers;
    if (seed == nullptr || !seed->feasible || seed->routes.size() <= 1) return nullptr;

    struct DeadlineScope {
        std::chrono::steady_clock::time_point previous;
        explicit DeadlineScope(std::chrono::steady_clock::time_point campaign_deadline)
            : previous(Searcher::deadline()) {
            Searcher::setDeadline(std::min(previous, campaign_deadline));
        }
        ~DeadlineScope() { Searcher::setDeadline(previous); }
    } deadline_scope(deadline);
    deadline = Searcher::deadline();
    const auto expired = [&]() { return std::chrono::steady_clock::now() >= deadline; };
    if (expired()) return nullptr;
    if (max_steps <= 0)
        max_steps = static_cast<long long>(EJECTION_STEPS_FACTOR_NUMERATOR) * n
            / EJECTION_STEPS_FACTOR_DENOMINATOR;

    auto buildSeq = [&](const std::vector<int> &base, int u, int p,
                        const std::vector<int> &E) {
        std::vector<int> seq;
        seq.reserve(base.size() + 1);
        size_t ei = 0;
        for (int i = 0; i <= static_cast<int>(base.size()); ++i) {
            if (i == p) seq.push_back(u);
            if (i < static_cast<int>(base.size())) {
                if (ei < E.size() && E[ei] == i) { ++ei; continue; }
                seq.push_back(base[i]);
            }
        }
        return seq;
    };

    penalty_.assign(n + 1, 1.0);
    pool_.clear();

    auto work = std::make_unique<Solution>(*seed);

    const size_t route_count = work->routes.size();
    std::vector<Node *> node_of(n + 1, nullptr);
    std::vector<int> owner(n + 1, -1);
    for (size_t r = 0; r < route_count; ++r)
        for (Node *node = work->routes[r]->head->next; node != work->routes[r]->head; node = node->next) {
            node_of[node->id] = node;
            owner[node->id] = static_cast<int>(r);
        }
    // Victim score per route r (higher = easier to dissolve):
    //   min_c pos_options(c)  least-relocatable customer (fail-first bottleneck)
    //   avg_c pos_options(c)  placement freedom per customer (supply/demand ratio)
    //   len(r)                dissolution cost, penalised
    // Victim score per route r (higher = easier to dissolve):
    //   min_c pos_options(c)   fewest feasible slots of any customer on r
    //                          (fail-first bottleneck customer)
    //   union_slots(r)         distinct slots (host, gap) feasible for at least
    //                          one customer of r (deduplicated redistribution room)
    //   len(r)                 dissolution cost, penalised
    // pos_options(c) counts the feasible insertion positions of customer c over
    // all other routes (segment-algebra feasibility).
    std::vector<int> pos_options(n + 1, 0);
    std::vector<int> union_slots(route_count, 0);
    std::vector<int> slot_stamp(route_count, -1);
    long long slot_id = 0;
    for (size_t r = 0; r < route_count; ++r) {
        Route *h = work->routes[r];
        const auto &hn = h->nodes;
        for (int j = 0; j < static_cast<int>(hn.size()); ++j) {
            if (expired()) return nullptr;
            Node *pj = hn[j], *nx = pj->next;
            ++slot_id;                                          // slot (h, j)
            for (int id = 1; id <= n; ++id) {
                if (owner[id] < 0 || owner[id] == static_cast<int>(r)) continue;
                Node *ci = node_of[id];
                EvalElem eej1(h, 0, j), ei(ci), eej2(h, j + 1, h->size);
                EvalElem ee = eej1.add(ei, data->distances[pj->id][id],
                                       data->time_distances[pj->id][id])
                                  .add(eej2, data->distances[id][nx->id],
                                       data->time_distances[id][nx->id]);
                if (ee.reverse_time > PRECISION || !capacityFeasible(ee.max_load, data->capacity)) continue;
                ++pos_options[id];
                const int v = owner[id];
                if (slot_stamp[v] != slot_id) { slot_stamp[v] = slot_id; ++union_slots[v]; }
            }
        }
    }
    std::vector<int> min_pos(route_count, INT_MAX);
    for (int id = 1; id <= n; ++id) {
        const int r = owner[id];
        if (r < 0) continue;
        min_pos[r] = std::min(min_pos[r], pos_options[id]);
    }
    auto normI = [](const std::vector<int> &values, std::vector<double> &out) {
        int lo = INT_MAX, hi = INT_MIN;
        for (int v : values)
            if (v != INT_MAX) { lo = std::min(lo, v); hi = std::max(hi, v); }
        out.resize(values.size());
        for (size_t i = 0; i < values.size(); ++i)
            out[i] = hi > lo && values[i] != INT_MAX
                ? static_cast<double>(values[i] - lo) / static_cast<double>(hi - lo) : 0.5;
    };
    std::vector<double> n_min;
    normI(min_pos, n_min);
    std::vector<int> len_raw(route_count);
    for (size_t r = 0; r < route_count; ++r) len_raw[r] = work->routes[r]->size - 1;
    std::vector<double> n_len, n_union;
    normI(len_raw, n_len);
    normI(union_slots, n_union);
    std::vector<size_t> order;
    for (size_t r = 0; r < route_count; ++r)
        order.push_back(r);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        const double sa = n_min[a] + n_union[a] - n_len[a];
        const double sb = n_min[b] + n_union[b] - n_len[b];
        if (sa != sb) return sa > sb;
        return a < b;
    });
    // A campaign ranks the victim routes by the current route priority and
    // cycles through a fixed set of the eight best-ranked ones.
    constexpr int candidate_count_limit = 8;
    const int total = static_cast<int>(order.size());
    const int candidate_count = std::min(candidate_count_limit, total);
    if (candidate_count <= 0 || expired()) return nullptr;
    const int visit = std::max(0, campaign - 1) % candidate_count;
    size_t victim = order[visit];

    Route *dissolved = work->routes[victim];
    for (Node *node = dissolved->head->next; node != dissolved->head; node = node->next) {
        pool_.push_back(node->id);
    }
    work->routes.erase(work->routes.begin() + victim);
    delete dissolved;
    work->update();

    long long steps = 0;
    double alpha = 1.0;
    while (!pool_.empty() && steps < max_steps && !expired()) {
        ++steps;

        int u = -1;
        if (pool_.size() > 1 && (int)pool_.size() <= params->mrv_pool_max) {
            int best_idx = -1, best_cnt = INT_MAX;
            double best_pen = INF;
            for (int i = 0; i < (int)pool_.size(); ++i) {
                const int cand = pool_[i];
                if (penalty_[cand] > params->ejection_pmax) { best_idx = i; break; }
                int cnt = 0;
                for (Route *route : work->routes) {
                    if (cnt > best_cnt) break;
                    if (route->removed || route->size <= 1) continue;
                    std::vector<int> base;
                    base.reserve(route->size);
                    for (Node *node = route->head->next; node != route->head; node = node->next)
                        base.push_back(node->id);
                    const int len = static_cast<int>(base.size());
                    for (int p = 0; p <= len; ++p) {
                        if (expired()) return nullptr;
                        std::vector<int> seq = buildSeq(base, cand, p, {});
                        double tw, ovl, cost;
                        if (evalSequence(seq, true, tw, ovl, cost)) {
                            ++cnt;
                            if (cnt > best_cnt) break;
                        }
                    }
                }
                if (cnt < best_cnt || (cnt == best_cnt && penalty_[cand] < best_pen)) {
                    best_cnt = cnt; best_pen = penalty_[cand];
                    best_idx = i;
                    if (best_cnt == 0 && best_pen <= 1.0) break;
                }
            }
            u = pool_[best_idx];
            pool_.erase(pool_.begin() + best_idx);
        } else {
            u = pool_.back();
            pool_.pop_back();
        }

        struct FeasOpt { Route *route; Node *pos; double delta; };
        std::vector<FeasOpt> feasible;
        for (Route *route : work->routes) {
            if (route->removed || route->size <= 1) continue;
            std::vector<int> base;
            base.reserve(route->size);
            for (Node *node = route->head->next; node != route->head; node = node->next)
                base.push_back(node->id);
            const int len = static_cast<int>(base.size());
            for (int p = 0; p <= len; ++p) {
                if (expired()) return nullptr;
                std::vector<int> seq = buildSeq(base, u, p, {});
                double tw, ovl, cost;
                if (evalSequence(seq, true, tw, ovl, cost)) {
                    feasible.push_back({route, route->nodes[p], cost - route->cost});
                }
            }
        }
        if (!feasible.empty()) {
            const size_t k = std::min<size_t>(3, feasible.size());
            if (k > 1) {
                std::nth_element(feasible.begin(), feasible.begin() + k - 1,
                                 feasible.end(), [](const FeasOpt &a, const FeasOpt &b) {
                                     return a.delta < b.delta;
                                 });
            }
            FeasOpt choice = feasible[k == 1 ? 0 : random->randomInt(static_cast<int>(k))];

            if (!pool_.empty() && k > 1) {
                const FeasOpt random_choice = choice;
                std::vector<std::vector<int>> route_bases(work->routes.size());
                for (size_t r = 0; r < work->routes.size(); ++r) {
                    Route *route = work->routes[r];
                    if (route->removed || route->size <= 1) continue;
                    for (Node *node = route->head->next; node != route->head; node = node->next)
                        route_bases[r].push_back(node->id);
                }
                std::vector<std::vector<int>> baseline(pool_.size(),
                    std::vector<int>(work->routes.size(), 0));
                for (size_t pi = 0; pi < pool_.size(); ++pi) {
                    const int customer = pool_[pi];
                    for (size_t r = 0; r < work->routes.size(); ++r) {
                        const std::vector<int> &base = route_bases[r];
                        if (base.empty()) continue;
                        for (int p = 0; p <= static_cast<int>(base.size()); ++p) {
                            if (expired()) return nullptr;
                            const std::vector<int> seq = buildSeq(base, customer, p, {});
                            double tw, ovl, cost;
                            if (evalSequence(seq, true, tw, ovl, cost))
                                ++baseline[pi][r];
                        }
                    }
                }

                int best_supported = -1;
                int best_slots = -1;
                std::vector<size_t> best_indices;
                for (size_t ci = 0; ci < k; ++ci) {
                    const FeasOpt &candidate = feasible[ci];
                    size_t route_index = work->routes.size();
                    for (size_t r = 0; r < work->routes.size(); ++r)
                        if (work->routes[r] == candidate.route) { route_index = r; break; }
                    if (route_index == work->routes.size()) continue;
                    size_t gap = candidate.route->nodes.size();
                    for (size_t p = 0; p < candidate.route->nodes.size(); ++p)
                        if (candidate.route->nodes[p] == candidate.pos) { gap = p; break; }
                    if (gap > route_bases[route_index].size()) continue;
                    const std::vector<int> candidate_route = buildSeq(
                        route_bases[route_index], u, static_cast<int>(gap), {});
                    int supported = 0;
                    int slots = 0;
                    for (size_t pi = 0; pi < pool_.size(); ++pi) {
                        const int customer = pool_[pi];
                        const int old_route_slots = baseline[pi][route_index];
                        int total_slots = 0;
                        for (int count : baseline[pi]) total_slots += count;
                        int new_route_slots = 0;
                        for (int p = 0; p <= static_cast<int>(candidate_route.size()); ++p) {
                            if (expired()) return nullptr;
                            const std::vector<int> seq = buildSeq(candidate_route, customer, p, {});
                            double tw, ovl, cost;
                            if (evalSequence(seq, true, tw, ovl, cost)) ++new_route_slots;
                        }
                        total_slots += new_route_slots - old_route_slots;
                        slots += total_slots;
                        if (total_slots > 0) ++supported;
                    }
                    if (supported > best_supported
                        || (supported == best_supported && slots > best_slots)) {
                        best_supported = supported;
                        best_slots = slots;
                        best_indices.assign(1, ci);
                    } else if (supported == best_supported && slots == best_slots) {
                        best_indices.push_back(ci);
                    }
                }
                if (!best_indices.empty()) {
                    size_t selected = best_indices.front();
                    for (size_t ci : best_indices) {
                        if (feasible[ci].route == random_choice.route
                            && feasible[ci].pos == random_choice.pos) {
                            selected = ci;
                            break;
                        }
                    }
                    choice = feasible[selected];
                }
            }

            if (expired()) return nullptr;
            choice.route->insert(choice.pos, new Node(data->nodes[u]));
            choice.route->update();

            continue;
        }

        Route *sq_route = nullptr;
        Node *sq_pos = nullptr;
        double sq_fp = INF, sq_tw = 0, sq_ovl = 0;
        for (Route *route : work->routes) {
            if (route->removed || route->size <= 1) continue;
            std::vector<int> base;
            for (Node *node = route->head->next; node != route->head; node = node->next)
                base.push_back(node->id);
            const int len = static_cast<int>(base.size());
            for (int p = 0; p <= len; ++p) {
                if (expired()) return nullptr;
                std::vector<int> seq = buildSeq(base, u, p, {});
                double tw, ovl, cost;
                evalSequence(seq, false, tw, ovl, cost);
                const double fp = ovl + alpha * tw + 1e-3 * (cost - route->cost);
                if (fp < sq_fp) {
                    sq_fp = fp;
                    sq_route = route;
                    sq_pos = route->nodes[p];
                    sq_tw = tw;
                    sq_ovl = ovl;
                }
            }
        }
        if (expired()) return nullptr;
        if (sq_route != nullptr) {

            auto snapshot = std::make_unique<Solution>(*work);
            sq_route->insert(sq_pos, new Node(data->nodes[u]));
            sq_route->update();

            work->update();

            const auto saved = Searcher::deadline();
            Searcher::setDeadline(std::min(saved,
                std::chrono::steady_clock::now() + std::chrono::milliseconds(EJECTION_SQUEEZE_MS)));
            work.reset(searcher->neighborhoodWalk(work.release(), nullptr));
            Searcher::setDeadline(saved);
            if (work->feasible) {

                continue;
            }

            penalty_[u] += 1.0;

            if (sq_ovl < sq_tw) alpha /= 0.99; else alpha *= 0.99;
            work = std::move(snapshot);

        } else {
            penalty_[u] += 1.0;
        }

        // The p > EJECTION_PMAX check sits after this round's penalty update:
        // a customer that just exceeded the cap leaves the chain before the
        // ejection search, saving one chain attempt when the pool still has
        // other customers.
        if (penalty_[u] > params->ejection_pmax && !pool_.empty()) {
            pool_.push_back(u);
            break;
        }

        Route *ej_route = nullptr;
        Node *ej_pos = nullptr;
        std::vector<Node*> ej_nodes;
        std::vector<int> ej_ids;
        double ej_psum = INF, ej_cost = INF;
        for (Route *route : work->routes) {
            if (route->removed || route->size <= 1) continue;
            std::vector<int> base;
            for (Node *node = route->head->next; node != route->head; node = node->next)
                base.push_back(node->id);
            const int len = static_cast<int>(base.size());
            auto better = [&](double psum, double cost) {
                return psum < ej_psum - PRECISION
                    || (psum < ej_psum + PRECISION && cost < ej_cost - PRECISION);
            };
            for (int p = 0; p <= len; ++p) {
                if (expired()) return nullptr;

                {
                    for (int j = 0; j < len; ++j) {
                        if (j == p - 1) continue;
                        const double psum = penalty_[base[j]];
                        if (psum > ej_psum + PRECISION) continue;
                        std::vector<int> seq = buildSeq(base, u, p, {j});
                        double tw, ovl, cost;
                        if (!evalSequence(seq, true, tw, ovl, cost)) continue;

                        const double rank_cost = cost - route->cost;
                        if (better(psum, rank_cost)) {
                            ej_psum = psum;
                            ej_cost = rank_cost;
                            ej_route = route;
                            ej_pos = (p == 0) ? route->head : route->nodes[p];
                            ej_nodes.assign(1, route->nodes[j + 1]);
                            ej_ids.assign(1, base[j]);
                        }
                    }

                    if (len <= 40) {
                        for (int j1 = 0; j1 < len; ++j1) {
                            if (expired()) return nullptr;
                            if (j1 == p - 1) continue;
                            const double p1 = penalty_[base[j1]];
                            if (p1 >= ej_psum) continue;
                            for (int j2 = j1 + 1; j2 < len; ++j2) {
                                if (j2 == p - 1) continue;
                                const double psum = p1 + penalty_[base[j2]];
                                if (psum > ej_psum + PRECISION) continue;
                                std::vector<int> seq = buildSeq(base, u, p, {j1, j2});
                                double tw, ovl, cost;
                                if (!evalSequence(seq, true, tw, ovl, cost)) continue;
                                const double rank_cost = cost - route->cost;
                                if (better(psum, rank_cost)) {
                                    ej_psum = psum;
                                    ej_cost = rank_cost;
                                    ej_route = route;
                                    ej_pos = (p == 0) ? route->head : route->nodes[p];
                                    ej_nodes.assign({route->nodes[j1 + 1], route->nodes[j2 + 1]});
                                    ej_ids.assign({base[j1], base[j2]});
                                }
                            }
                        }
                    }
                }
            }
        }

        if (ej_route == nullptr && penalty_[u] > ADAPT_K3_PEN) {
            for (Route *route : work->routes) {
                if (route->removed || route->size <= 1) continue;
                std::vector<int> base;
                for (Node *node = route->head->next; node != route->head; node = node->next)
                    base.push_back(node->id);
                const int len = static_cast<int>(base.size());
                if (len > 30) continue;
                auto better3 = [&](double psum, double cost) {
                    return psum < ej_psum - PRECISION
                        || (psum < ej_psum + PRECISION && cost < ej_cost - PRECISION);
                };
                for (int p = 0; p <= len && ej_route == nullptr; ++p) {
                    for (int j1 = 0; j1 < len && ej_route == nullptr; ++j1) {
                        if (expired()) return nullptr;
                        if (j1 == p - 1) continue;
                        const double p1 = penalty_[base[j1]];
                        for (int j2 = j1 + 1; j2 < len && ej_route == nullptr; ++j2) {
                            if (j2 == p - 1) continue;
                            const double p12 = p1 + penalty_[base[j2]];
                            for (int j3 = j2 + 1; j3 < len; ++j3) {
                                if (j3 == p - 1) continue;
                                const double psum = p12 + penalty_[base[j3]];
                                std::vector<int> seq = buildSeq(base, u, p, {j1, j2, j3});
                                double tw, ovl, cost;
                                if (!evalSequence(seq, true, tw, ovl, cost)) continue;
                                const double rank_cost = cost - route->cost;
                                if (better3(psum, rank_cost)) {
                                    ej_psum = psum;
                                    ej_cost = rank_cost;
                                    ej_route = route;
                                    ej_pos = (p == 0) ? route->head : route->nodes[p];
                                    ej_nodes.assign({route->nodes[j1 + 1], route->nodes[j2 + 1],
                                                     route->nodes[j3 + 1]});
                                    ej_ids.assign({base[j1], base[j2], base[j3]});
                                }
                            }
                        }
                    }
                }
            }
        }

        if (ej_route == nullptr) {
            pool_.push_back(u);

            break;
        }
        if (expired()) return nullptr;
        for (Node *nd : ej_nodes) {
            ej_route->remove(nd);
            delete nd;
        }
        ej_route->insert(ej_pos, new Node(data->nodes[u]));
        ej_route->update();

        for (int id : ej_ids) pool_.push_back(id);

    }


    if (!pool_.empty() && (!recover_failed_campaign || expired())) return nullptr;

    // RecoverSameFleet in the pseudocode.
    if (!pool_.empty()) {
        Route *restored = new Route(data->depot);
        restored->update();
        work->routes.push_back(restored);

        bool recovered = true;
        // Reinsert the stranded customers one by one, largest net unloading
        // (delivery - pickup) first. Concentrate them on the new route first;
        // only fall back to the existing fleet when the new route cannot take
        // a customer. Scanning the fleet first would consume the insertion
        // slots the next fleet-reduction round needs.
        std::vector<int> insert_order = pool_;
        const auto &nodes = data->nodes;
        std::stable_sort(insert_order.begin(), insert_order.end(),
            [&](int a, int b) {
                return nodes[a].delivery - nodes[a].pickup
                    > nodes[b].delivery - nodes[b].pickup;
            });
        std::vector<Route *> route_order;
        route_order.push_back(restored);
        for (Route *route : work->routes)
            if (route != restored) route_order.push_back(route);
        for (int u : insert_order) {
            if (expired()) return nullptr;
            bool placed = false;
            for (Route *route : route_order) {
                std::vector<int> base;
                for (Node *n = route->head->next; n != route->head; n = n->next)
                    base.push_back(n->id);
                for (int p = 0; p <= static_cast<int>(base.size()) && !placed; ++p) {
                    if (expired()) return nullptr;
                    std::vector<int> seq = base;
                    seq.insert(seq.begin() + p, u);
                    double tw, ovl, cost;
                    if (!evalSequence(seq, true, tw, ovl, cost)) continue;
                    route->insert(route->nodes[p], new Node(data->nodes[u]));
                    route->update();
                    placed = true;
                }
                if (placed) break;
            }
            if (!placed) { recovered = false; break; }
        }
        work->update();
        const bool valid_recovery = recovered && work->feasible && validate(work.get());
        const Solution *allowance_reference = recovery_reference != nullptr
            ? recovery_reference : seed;
        const bool recovered_different_routing = valid_recovery && !work->sameRouting(*seed);

        const bool run_recovery_walk = valid_recovery && !expired();
        if (run_recovery_walk) {
            const auto previous_deadline = Searcher::deadline();
            // Scale the recovery walk with instance size: 400 ms per 100 customers.
            const long long recovery_walk_limit_ms =
                400LL * static_cast<long long>(data->nb_customers) / 100LL;
            const auto walk_deadline = std::min(previous_deadline,
                std::chrono::steady_clock::now()
                    + std::chrono::milliseconds(recovery_walk_limit_ms));
            Searcher::setDeadline(walk_deadline);
            work.reset(searcher->neighborhoodWalk(work.release(), nullptr));
            Searcher::setDeadline(previous_deadline);
        }

        const bool valid_after_walk = work != nullptr && work->feasible && validate(work.get());
        const bool better_objective_after_walk = valid_after_walk && work->betterThan(seed);
        const double band_reference = distance_basis
            ? static_cast<double>(allowance_reference->cost)
            : allowance_reference->total_cost;
        const double band_value = distance_basis
            ? static_cast<double>(work->cost)
            : work->total_cost;
        const bool within_recovery_allowance = valid_after_walk && recovered_different_routing
            && band_value <= band_reference
                * (1.0 + recovery_start_gap) + PRECISION;
        const bool adoptable_recovery = valid_after_walk
            && (better_objective_after_walk || within_recovery_allowance);

        if (adoptable_recovery) return work.release();
        return nullptr;
    }

    work->update();
    if (!expired()) {
        work.reset(searcher->neighborhoodWalk(work.release(), nullptr));
    }
    if (work->feasible) {
        work->update();
        const bool valid = validate(work.get());
        const bool objective_improved = valid && work->betterThan(seed);
        if (objective_improved) {

            EFR_ILS_ASSERT(validate(work.get()));
            EFR_ILS_ASSERT(work->nb_vehicle == static_cast<int>(work->routes.size()));

            return work.release();
        }

    }

    return nullptr;
}
