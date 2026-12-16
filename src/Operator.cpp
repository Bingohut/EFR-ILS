#include "Operator.hpp"

static std::vector<int> g_perm_rids, g_perm_a, g_perm_b;

Random *Operator::random = nullptr;
Parameters *Operator::params = nullptr;
Data *Operator::data = nullptr;

void Operator::setContext(Random *_random, Parameters *_params, Data *_data) {
    Operator::random = _random;
    Operator::params = _params;
    Operator::data = _data;
}

void Operator::init(bool flag) {
    adjust_factor = params->adjust_factor;

    pair_cache_.clear();
    route_stamp_.clear();
    num_updates_ = 1;

    repair_walk_ = !flag;
    lahc_walk_ = false;
    accept_threshold_ = -PRECISION;
    if (flag) {

        w1 = min_pr, w2 = min_pr;

    } else {

        w1 = max_pr, w2 = max_pr;
    }
    cost_coef = w0;
    time_coef = random->randomDouble(0.5, 1.5) * w1;
    load_coef = random->randomDouble(0.5, 1.5) * w2;
}

void Operator::update(Solution *solution) {
    if (solution->tw_feasible) {
        w1 = std::max(w1 * adjust_factor, min_pr);
    } else {
        w1 = std::min(w1 / adjust_factor, max_pr);
    }
    if (solution->cap_feasible) {
        w2 = std::max(w2 * adjust_factor, min_pr);
    } else {
        w2 = std::min(w2 / adjust_factor, max_pr);
    }
    time_coef = random->randomDouble(0.5, 1.5) * w1;
    load_coef = random->randomDouble(0.5, 1.5) * w2;
}


bool Operator::betterMove(EvalResult &res, double score) {
    return std::abs(score) > PRECISION && score < res.score;
}

uint64_t Operator::pairKey(int op, int i, int j) const {

    return (static_cast<uint64_t>(op) << 40)
         ^ (static_cast<uint64_t>(i) << 20)
         ^  static_cast<uint64_t>(j);
}

bool Operator::pairUnchanged(int op, int i, int j, int r_size) {

    if (route_stamp_.size() != static_cast<size_t>(r_size)) {

        route_stamp_.assign(r_size, num_updates_);
        pair_cache_.clear();
        return false;
    }
    auto it = pair_cache_.find(pairKey(op, i, j));
    if (it == pair_cache_.end()) return false;
    auto const &e = it->second;
    if (e.stamp < route_stamp_[i] || e.stamp < route_stamp_[j]) return false;
    if (!e.evaluated) {

        if (accept_threshold_ > e.threshold + PRECISION) return false;
        return true;
    }

    return lahc_walk_;
}

void Operator::pairScanned(int op, int i, int j, bool evaluated, int r_size) {
    if (route_stamp_.size() != static_cast<size_t>(r_size)) {
        route_stamp_.assign(r_size, num_updates_);
        pair_cache_.clear();
    }
    pair_cache_[pairKey(op, i, j)] = {num_updates_, evaluated, accept_threshold_};
}

void Operator::recordPairScan(int op, int i, int j, int ev0,
                              EvalResult &res, int r_size) {

    pairScanned(op, i, j, res.evaluated > ev0, r_size);
}

void Operator::moveApplied(Solution *solution, Route *a, Route *b) {
    ++num_updates_;
    auto const &routes = solution->routes;
    if (routes.size() != route_stamp_.size()) {
        route_stamp_.assign(routes.size(), num_updates_);
        pair_cache_.clear();
    }
    for (auto *r : {a, b}) {
        if (r == nullptr) continue;
        for (size_t idx = 0; idx < routes.size(); ++idx)
            if (routes[idx] == r) {
                route_stamp_[idx] = num_updates_;
                break;
            }
    }
}

bool Operator::skip(int id1, int id2) {
    return !data->feasibility_matrix[id1][id2];
}

double Operator::getScore(double cost_delta, double time_delta, double load_delta) const {
    return cost_coef * cost_delta +
           time_coef * data->dist_time_ratio * time_delta +
           load_coef * data->std_dist_delta * load_delta / data->capacity;
}

void Operator::_intraRelocate(Route *route, int len, EvalResult &res) {
    const auto &nodes = route->nodes;
    int size = nodes.size();
    random->randomIntsInto(size, g_perm_a);
    const std::vector<int> &indices = g_perm_a;

    bool can_prune = route->reverse_time < PRECISION && route->overload < PRECISION;

    for (auto i : indices) {
        if (i >= (size + 1 - len)) continue;
        if (nodes[i]->id == 0) continue;

        Node *first_i = nodes[i], *last_i = nodes[i+len-1];
        Node *prev_i = first_i->prev, *next_i = last_i->next;
        double dist4 = data->distances[prev_i->id][next_i->id];
        double time_dist4 = data->time_distances[prev_i->id][next_i->id];
        double rem_a = data->distances[prev_i->id][first_i->id];
        double rem_b = data->distances[last_i->id][next_i->id];
        EvalElem seg = EvalElem(route, i, i+len-1);
        EvalElem pre = EvalElem(route, 0, i-1);
        EvalElem suf = EvalElem(route, i+len, size);
        for (auto j : indices) {
            if (i <= j && j <= (i + len - 1)) continue;
            if (nodes[i]->id == nodes[j]->id || nodes[j]->next->id == nodes[i]->id) continue;
            Node *pj = nodes[j];
            Node *next_j = pj->next;
            if (skip(pj->id, first_i->id) || skip(last_i->id, next_j->id) ||
                skip(prev_i->id, next_i->id)) continue;
            double dist5 = data->distances[pj->id][first_i->id], dist6 = data->distances[last_i->id][next_j->id];

            if (can_prune) {
                double bound1 = dist4 + dist5 + dist6 - rem_a - rem_b - data->distances[pj->id][next_j->id];
                if (bound1 >= accept_threshold_) continue;

                if (res.score < accept_threshold_ && bound1 >= res.score + PRECISION) {
                    ++res.evaluated;
                    continue;
                }
            }
            res.evaluated++;
            double time_dist5 = data->time_distances[pj->id][first_i->id], time_dist6 = data->time_distances[last_i->id][next_j->id];
            EvalElem ee;
            if (i < j) {

                EvalElem ee3 = EvalElem(route, i+len, j), ee4 = EvalElem(route, j+1, size);
                ee = pre.add(ee3, dist4, time_dist4).add(seg, dist5, time_dist5).add(ee4, dist6, time_dist6);
            } else {

                EvalElem ee1 = EvalElem(route, 0, j), ee2 = EvalElem(route, j+1, i-1);
                ee = ee1.add(seg, dist5, time_dist5).add(ee2, dist6, time_dist6).add(suf, dist4, time_dist4);
            }

            double overload = capacityOverload(ee.max_load, data->capacity);

            double cost_delta = ee.cost - route->cost;
            double time_delta = ee.reverse_time - route->reverse_time;
            double load_delta = overload - route->overload;
            double score = getScore(cost_delta, time_delta, load_delta);

            if (betterMove(res, score)) {
                res.empty = false;
                res.score = score;
                res.ri = route;
                res.rj = nullptr;
                res.spi = SuperNode(first_i, last_i);
                res.pj = pj;

            }
        }
    }
}

void Operator::_intraSwap(Route *route, int len_i, int len_j, EvalResult &res) {
    const auto &nodes = route->nodes;
    int size = nodes.size();
    random->randomIntsInto(size, g_perm_a);
    const std::vector<int> &indices = g_perm_a;
    bool can_prune = route->reverse_time < PRECISION && route->overload < PRECISION;

    for (auto i : indices) {
        if (i >= (size + 1 - len_i)) continue;
        if (nodes[i]->id == 0) continue;

        Node *first_i = nodes[i], *last_i = nodes[i+len_i-1];
        Node *prev_i = first_i->prev, *next_i = last_i->next;
        double rem_a = data->distances[prev_i->id][first_i->id];
        double rem_b = data->distances[last_i->id][next_i->id];
        EvalElem ee1 = EvalElem(route, 0, i-1), ee2 = EvalElem(route, i, i+len_i-1);
        for (auto j : indices) {
            if (j < i + len_i || j >= (size + 1 - len_j)) continue;
            Node *first_j = nodes[j], *last_j = nodes[j+len_j-1];
            Node *prev_j = first_j->prev, *next_j = last_j->next;
            if (next_i->id == first_j->id || next_j->id == first_i->id) continue;
            if (skip(prev_i->id, first_j->id) || skip(last_j->id, next_i->id) ||
                skip(prev_j->id, first_i->id) || skip(last_i->id, next_j->id)) continue;
            double dist5 = data->distances[prev_i->id][first_j->id], dist6 = data->distances[last_j->id][next_i->id], dist7 = data->distances[prev_j->id][first_i->id], dist8 = data->distances[last_i->id][next_j->id];
            if (can_prune) {
                double bound2 = dist5 + dist6 + dist7 + dist8
                    - rem_a - rem_b
                    - data->distances[prev_j->id][first_j->id] - data->distances[last_j->id][next_j->id];
                if (bound2 >= accept_threshold_) continue;
                if (res.score < accept_threshold_ && bound2 >= res.score + PRECISION) { ++res.evaluated; continue; }
            }
            res.evaluated++;
            double time_dist5 = data->time_distances[prev_i->id][first_j->id], time_dist6 = data->time_distances[last_j->id][next_i->id], time_dist7 = data->time_distances[prev_j->id][first_i->id], time_dist8 = data->time_distances[last_i->id][next_j->id];

            EvalElem ee3 = EvalElem(route, i+len_i, j-1), ee4 = EvalElem(route, j, j+len_j-1), ee5 = EvalElem(route, j+len_j, size);
            EvalElem ee = ee1.add(ee4, dist5, time_dist5).add(ee3, dist6, time_dist6).add(ee2, dist7, time_dist7).add(ee5, dist8, time_dist8);
            double overload = capacityOverload(ee.max_load, data->capacity);

            double cost_delta = ee.cost - route->cost;
            double time_delta = ee.reverse_time - route->reverse_time;
            double load_delta = overload - route->overload;
            double score = getScore(cost_delta, time_delta, load_delta);

            if (betterMove(res, score)) {
                res.empty = false;
                res.score = score;
                res.ri = route;
                res.rj = nullptr;
                res.spi = SuperNode(first_i, last_i);
                res.spj = SuperNode(first_j, last_j);

            }
        }
    }
}

void Operator::_interRelocate(Route *ri, Route *rj, int len, EvalResult &res) {
    const auto &nodes_i = ri->nodes;
    const auto &nodes_j = rj->nodes;
    int size_i = nodes_i.size(), size_j = nodes_j.size();
    random->randomIntsInto(size_i, g_perm_a);
    random->randomIntsInto(size_j, g_perm_b);
    const std::vector<int> &indices_i = g_perm_a;
    const std::vector<int> &indices_j = g_perm_b;
    bool can_prune = ri->reverse_time < PRECISION && ri->overload < PRECISION &&
                     rj->reverse_time < PRECISION && rj->overload < PRECISION;

    for (auto i : indices_i) {
        if (i >= size_i + 1 - len) continue;
        if (nodes_i[i]->id == 0) continue;

        Node *first_i = nodes_i[i], *last_i = nodes_i[i+len-1];
        Node *prev_i = first_i->prev, *next_i = last_i->next;
        double dist4 = data->distances[prev_i->id][next_i->id];
        double time_dist4 = data->time_distances[prev_i->id][next_i->id];
        double rem_a = data->distances[prev_i->id][first_i->id];
        double rem_b = data->distances[last_i->id][next_i->id];
        EvalElem eei1 = EvalElem(ri, 0, i-1), eei2 = EvalElem(ri, i, i+len-1), eei3 = EvalElem(ri, i+len, ri->size);
        EvalElem ee1 = eei1.add(eei3, dist4, time_dist4);
        double overload1 = capacityOverload(ee1.max_load, data->capacity);
        double cost_delta1 = ee1.cost - ri->cost;
        double load_delta1 = overload1 - ri->overload;
        double in_seg = ri->in_load_matrix[i][i+len-1];

        for (auto j : indices_j) {
            Node *pj = nodes_j[j];
            Node *next_j = pj->next;
            if (skip(pj->id, first_i->id) || skip(last_i->id, next_j->id) ||
                skip(prev_i->id, next_i->id)) continue;
            double dist5 = data->distances[pj->id][first_i->id], dist6 = data->distances[last_i->id][next_j->id];

            double cost_edge = dist4 + dist5 + dist6 - rem_a - rem_b - data->distances[pj->id][next_j->id];

            if (can_prune) {
                if (cost_edge >= accept_threshold_) continue;
                if (res.score < accept_threshold_ && cost_edge >= res.score + PRECISION) {
                    ++res.evaluated;
                    continue;
                }

                if (data->monotone_load) {
                    double ee2_max_load = (rj->max_load_matrix[0][j] + in_seg) + rj->in_load_matrix[j+1][rj->size];
                    double overload2 = capacityOverload(ee2_max_load, data->capacity);
                    double load_delta = load_delta1 + (overload2 - rj->overload);
                    double bound3 = cost_coef * cost_edge
                        + load_coef * data->std_dist_delta * load_delta / data->capacity;
                    if (bound3 >= accept_threshold_) continue;
                    if (res.score < accept_threshold_ && bound3 >= res.score + PRECISION) {
                        ++res.evaluated;
                        continue;
                    }
                }
            }
            res.evaluated++;
            double time_dist5 = data->time_distances[pj->id][first_i->id], time_dist6 = data->time_distances[last_i->id][next_j->id];
            EvalElem eej1 = EvalElem(rj, 0, j), eej2 = EvalElem(rj, j+1, rj->size);
            EvalElem ee2 = eej1.add(eei2, dist5, time_dist5).add(eej2, dist6, time_dist6);

            double overload2 = capacityOverload(ee2.max_load, data->capacity);

            double cost_delta2 = ee2.cost - rj->cost;
            double cost_delta = cost_delta1 + cost_delta2;
            double time_delta1 = ee1.reverse_time - ri->reverse_time;
            double time_delta2 = ee2.reverse_time - rj->reverse_time;
            double time_delta = time_delta1 + time_delta2;
            double load_delta2 = overload2 - rj->overload;
            double load_delta = load_delta1 + load_delta2;
            double score = getScore(cost_delta, time_delta, load_delta);

            if (betterMove(res, score)) {
                res.empty = false;
                res.score = score;
                res.ri = ri;
                res.rj = rj;
                res.spi = SuperNode(first_i, last_i);
                res.pj = pj;

            }
        }
    }
}

void Operator::_interSwap(Route *ri, Route *rj, int len_i, int len_j, EvalResult &res) {
    const auto &nodes_i = ri->nodes;
    const auto &nodes_j = rj->nodes;
    int size_i = nodes_i.size(), size_j = nodes_j.size();
    random->randomIntsInto(size_i, g_perm_a);
    random->randomIntsInto(size_j, g_perm_b);
    const std::vector<int> &indices_i = g_perm_a;
    const std::vector<int> &indices_j = g_perm_b;
    bool can_prune = ri->reverse_time < PRECISION && ri->overload < PRECISION &&
                     rj->reverse_time < PRECISION && rj->overload < PRECISION;
    for (auto i : indices_i) {
        if (i >= (size_i + 1 - len_i)) continue;
        if (nodes_i[i]->id == 0) continue;

        Node *first_i = nodes_i[i], *last_i = nodes_i[i+len_i-1];
        Node *prev_i = first_i->prev, *next_i = last_i->next;
        double rem_a = data->distances[prev_i->id][first_i->id];
        double rem_b = data->distances[last_i->id][next_i->id];
        EvalElem eei1 = EvalElem(ri, 0, i-1), eei2 = EvalElem(ri, i, i+len_i-1), eei3 = EvalElem(ri, i+len_i, ri->size);
        double max_pre_i = ri->max_load_matrix[0][i-1];
        double in_tail_i = ri->in_load_matrix[i+len_i][ri->size];
        double in_seg_i = ri->in_load_matrix[i][i+len_i-1];
        for (auto j : indices_j) {
            if (j >= (size_j + 1 - len_j)) continue;
            if (nodes_j[j]->id == 0) continue;
            Node *first_j = nodes_j[j];
            Node *last_j = nodes_j[j+len_j-1];
            Node *prev_j = first_j->prev, *next_j = last_j->next;
            if (skip(prev_i->id, first_j->id) || skip(last_j->id, next_i->id) ||
                skip(prev_j->id, first_i->id) || skip(last_i->id, next_j->id)) continue;
            double dist5 = data->distances[prev_i->id][first_j->id], dist6 = data->distances[last_j->id][next_i->id], dist7 = data->distances[prev_j->id][first_i->id], dist8 = data->distances[last_i->id][next_j->id];

            double cost_edge = dist5 + dist6 + dist7 + dist8
                - rem_a - rem_b
                - data->distances[prev_j->id][first_j->id] - data->distances[last_j->id][next_j->id];
            if (can_prune) {
                if (cost_edge >= accept_threshold_) continue;
                if (res.score < accept_threshold_ && cost_edge >= res.score + PRECISION) { ++res.evaluated; continue; }

                if (data->monotone_load) {
                    double ee1_max_load = (max_pre_i + rj->in_load_matrix[j][j+len_j-1]) + in_tail_i;
                    double ee2_max_load = (rj->max_load_matrix[0][j-1] + in_seg_i) + rj->in_load_matrix[j+len_j][rj->size];
                    double overload1 = capacityOverload(ee1_max_load, data->capacity);
                    double overload2 = capacityOverload(ee2_max_load, data->capacity);
                    double load_delta = (overload1 - ri->overload) + (overload2 - rj->overload);
                    double bound3 = cost_coef * cost_edge
                        + load_coef * data->std_dist_delta * load_delta / data->capacity;
                    if (bound3 >= accept_threshold_) continue;
                    if (res.score < accept_threshold_ && bound3 >= res.score + PRECISION) { ++res.evaluated; continue; }
                }
            }
            res.evaluated++;
            double time_dist5 = data->time_distances[prev_i->id][first_j->id], time_dist6 = data->time_distances[last_j->id][next_i->id], time_dist7 = data->time_distances[prev_j->id][first_i->id], time_dist8 = data->time_distances[last_i->id][next_j->id];
            EvalElem eej1 = EvalElem(rj, 0, j-1), eej2 = EvalElem(rj, j, j+len_j-1), eej3 = EvalElem(rj, j+len_j, rj->size);
            EvalElem ee1 = eei1.add(eej2, dist5, time_dist5).add(eei3, dist6, time_dist6);
            EvalElem ee2 = eej1.add(eei2, dist7, time_dist7).add(eej3, dist8, time_dist8);
            double overload1 = capacityOverload(ee1.max_load, data->capacity);
            double overload2 = capacityOverload(ee2.max_load, data->capacity);

            double cost_delta1 = ee1.cost - ri->cost, cost_delta2 = ee2.cost - rj->cost;
            double cost_delta = cost_delta1 + cost_delta2;
            double time_delta1 = ee1.reverse_time - ri->reverse_time;
            double time_delta2 = ee2.reverse_time - rj->reverse_time;
            double time_delta = time_delta1 + time_delta2;
            double load_delta1 = overload1 - ri->overload;
            double load_delta2 = overload2 - rj->overload;
            double load_delta = load_delta1 + load_delta2;
            double score = getScore(cost_delta, time_delta, load_delta);

            if (betterMove(res, score)) {
                res.empty = false;
                res.score = score;
                res.ri = ri;
                res.rj = rj;
                res.spi = SuperNode(first_i, last_i);
                res.spj = SuperNode(first_j, last_j);

            }
        }
    }
}

void Operator::_twoOptStar(Route *ri, Route *rj, EvalResult &res) {
    const auto &nodes_i = ri->nodes;
    const auto &nodes_j = rj->nodes;
    int size_i = nodes_i.size(), size_j = nodes_j.size();
    random->randomIntsInto(size_i, g_perm_a);
    random->randomIntsInto(size_j, g_perm_b);
    const std::vector<int> &indices_i = g_perm_a;
    const std::vector<int> &indices_j = g_perm_b;
    bool can_prune = ri->reverse_time < PRECISION && ri->overload < PRECISION &&
                     rj->reverse_time < PRECISION && rj->overload < PRECISION;
    for (auto i : indices_i) {

        Node *pi = nodes_i[i];
        Node *pi_next = pi->next;
        double rem_i = data->distances[pi->id][pi_next->id];
        double eei1_max_load = ri->max_load_matrix[0][i];
        double eei2_in_load = ri->in_load_matrix[i+1][ri->size];
        for (auto j : indices_j) {
            if (pi->id == 0 && nodes_j[j]->id == 0) continue;
            if (pi_next->id == 0 && nodes_j[j]->next->id == 0) continue;
            Node *pj = nodes_j[j];
            Node *pj_next = pj->next;
            if (skip(pi->id, pj_next->id) || skip(pj->id, pi_next->id)) continue;
            double dist3 = data->distances[pi->id][pj_next->id], dist4 = data->distances[pj->id][pi_next->id];

            double cost_edge = dist3 + dist4 - rem_i - data->distances[pj->id][pj_next->id];
            if (can_prune) {
                if (cost_edge >= accept_threshold_) continue;
                if (res.score < accept_threshold_ && cost_edge >= res.score + PRECISION) { ++res.evaluated; continue; }

                if (data->monotone_load) {
                    double ee1_max_load = eei1_max_load + rj->in_load_matrix[j+1][rj->size];
                    double ee2_max_load = rj->max_load_matrix[0][j] + eei2_in_load;
                    double overload1 = capacityOverload(ee1_max_load, data->capacity);
                    double overload2 = capacityOverload(ee2_max_load, data->capacity);
                    double load_delta = (overload1 - ri->overload) + (overload2 - rj->overload);
                    double bound3 = cost_coef * cost_edge
                        + load_coef * data->std_dist_delta * load_delta / data->capacity;
                    if (bound3 >= accept_threshold_) continue;
                    if (res.score < accept_threshold_ && bound3 >= res.score + PRECISION) { ++res.evaluated; continue; }
                }
            }
            res.evaluated++;
            double time_dist3 = data->time_distances[pi->id][pj_next->id], time_dist4 = data->time_distances[pj->id][pi_next->id];

            EvalElem eei1 = EvalElem(ri, 0, i), eei2 = EvalElem(ri, i+1, ri->size);
            EvalElem eej1 = EvalElem(rj, 0, j), eej2 = EvalElem(rj, j+1, rj->size);
            EvalElem ee1 = eei1.add(eej2, dist3, time_dist3), ee2 = eej1.add(eei2, dist4, time_dist4);
            double overload1 = capacityOverload(ee1.max_load, data->capacity);
            double overload2 = capacityOverload(ee2.max_load, data->capacity);
            double cost_delta = ee1.cost + ee2.cost - ri->cost - rj->cost;
            double time_delta1 = ee1.reverse_time - ri->reverse_time;
            double time_delta2 = ee2.reverse_time - rj->reverse_time;
            double time_delta = time_delta1 + time_delta2;
            double load_delta1 = overload1 - ri->overload;
            double load_delta2 = overload2 - rj->overload;
            double load_delta = load_delta1 + load_delta2;
            double score = getScore(cost_delta, time_delta, load_delta);

            if (betterMove(res, score)) {
                res.empty = false;
                res.score = score;
                res.ri = ri;
                res.rj = rj;
                res.pi = pi;
                res.pj = pj;

            }
        }
    }
}

void Operator::_intraTwoOpt(Route *route, EvalResult &res) {
    auto nodes = route->nodes;
    int size = nodes.size();
    if (size < 3) return;
    random->randomIntsInto(size, g_perm_a);
    random->randomIntsInto(size, g_perm_b);
    const std::vector<int> &indices_lo = g_perm_a;
    const std::vector<int> &indices_hi = g_perm_b;
    bool can_prune = route->reverse_time < PRECISION && route->overload < PRECISION;

    for (auto lo : indices_lo) {
        if (nodes[lo]->id == 0) continue;
        Node *first = nodes[lo], *prev_n = first->prev;
        for (auto hi : indices_hi) {
            if (hi <= lo) continue;
            Node *last = nodes[hi], *next_n = last->next;
            if (skip(prev_n->id, last->id) || skip(first->id, next_n->id)) continue;

            double cost_edge = data->distances[prev_n->id][last->id]
                             + data->distances[first->id][next_n->id]
                             - data->distances[prev_n->id][first->id]
                             - data->distances[last->id][next_n->id];
            if (can_prune) {
                if (cost_edge >= accept_threshold_) continue;
                if (res.score < accept_threshold_ && cost_edge >= res.score + PRECISION) { ++res.evaluated; continue; }
            }
            res.evaluated++;

            EvalElem pre = EvalElem(route, 0, lo - 1);
            EvalElem mid = EvalElem::reversed(route, lo, hi, data->monotone_load);
            EvalElem suf = EvalElem(route, hi + 1, size);
            double td_a = data->time_distances[prev_n->id][last->id];
            double td_b = data->time_distances[first->id][next_n->id];
            EvalElem ee = pre.add(mid, data->distances[prev_n->id][last->id], td_a)
                              .add(suf, data->distances[first->id][next_n->id], td_b);
            double overload = capacityOverload(ee.max_load, data->capacity);

            double cost_delta = ee.cost - route->cost;
            double time_delta = ee.reverse_time - route->reverse_time;
            double load_delta = overload - route->overload;
            double score = getScore(cost_delta, time_delta, load_delta);

            if (betterMove(res, score)) {
                res.empty = false;
                res.score = score;
                res.ri = route;
                res.rj = nullptr;
                res.spi = SuperNode(first, last);
                res.pj = nullptr;

            }
        }
    }
}

EvalResult Operator::twoOptIntra(Solution *solution) {
    EvalResult res;

    if (repair_walk_) return res;

    if (!data->symmetric) return res;
    int r_size = solution->routes.size();
    random->randomIntsInto(r_size, g_perm_rids);
    const std::vector<int> &rids = g_perm_rids;
    for (auto &i : rids) {
        if (pairUnchanged(6000, i, i, r_size)) continue;
        int ev0 = res.evaluated;

        _intraTwoOpt(solution->routes[i], res);
        recordPairScan(6000, i, i, ev0, res, r_size);
    }
    if (!res.empty && res.score < accept_threshold_) {
        solution->twoOptIntra(res.ri, res.spi.first, res.spi.last);
        res.accepted = true;

        moveApplied(solution, res.ri, nullptr);
    }
    return res;
}

EvalResult Operator::relocate(Solution *solution, int len) {
    EvalResult res;

    int r_size = solution->routes.size();
    random->randomIntsInto(r_size, g_perm_rids);
    std::vector<int> &rids = g_perm_rids;

    if (r_size >= 2) {
        for (auto &i: rids) {
            for (auto &j: rids) {
                if (i == j) continue;
                if (pairUnchanged(1000 + len, i, j, r_size)) continue;
                int ev0 = res.evaluated;

                _interRelocate(solution->routes[i], solution->routes[j], len, res);
                recordPairScan(1000 + len, i, j, ev0, res, r_size);
            }
        }
    }

    for (auto &i: rids) {
        if (pairUnchanged(1000 + len, i, i, r_size)) continue;
        int ev0 = res.evaluated;

        _intraRelocate(solution->routes[i], len, res);
        recordPairScan(1000 + len, i, i, ev0, res, r_size);
    }
    if (!res.empty && res.score < accept_threshold_) {
        solution->relocate(res.ri, res.rj, res.spi, res.pj);
        res.accepted = true;

        moveApplied(solution, res.ri, res.rj);
    }

    return res;
}

EvalResult Operator::swap(Solution *solution, int len_i, int len_j) {
    EvalResult res;
    int r_size = solution->routes.size();
    random->randomIntsInto(r_size, g_perm_rids);
    const std::vector<int> &rids = g_perm_rids;

    if (r_size >= 2) {
        for (auto &i: rids) {
            for (auto &j: rids) {

                if (i == j || (len_i == len_j && i > j)) continue;
                int op = 2000 + len_i * 10 + len_j;
                if (pairUnchanged(op, i, j, r_size)) continue;
                int ev0 = res.evaluated;

                _interSwap(solution->routes[i], solution->routes[j], len_i, len_j, res);
                recordPairScan(op, i, j, ev0, res, r_size);
            }
        }
    }

    for (auto &i: rids) {
        int op = 4000 + len_i * 10 + len_j;
        if (pairUnchanged(op, i, i, r_size)) continue;
        int ev0 = res.evaluated;

        _intraSwap(solution->routes[i], len_i, len_j, res);
        recordPairScan(op, i, i, ev0, res, r_size);
        if (len_i != len_j) {
            int op_rev = 4000 + len_j * 10 + len_i;
            if (pairUnchanged(op_rev, i, i, r_size)) continue;
            int ev1 = res.evaluated;
            _intraSwap(solution->routes[i], len_j, len_i, res);
            recordPairScan(op_rev, i, i, ev1, res, r_size);
        }
    }

    if (!res.empty && res.score < accept_threshold_) {
        solution->swap(res.ri, res.rj, res.spi, res.spj);
        res.accepted = true;

        moveApplied(solution, res.ri, res.rj);
    }

    return res;
}

EvalResult Operator::twoOptStar(Solution *solution) {
    EvalResult res;
    int r_size = solution->routes.size();
    if (r_size < 2) return res;
    random->randomIntsInto(r_size, g_perm_rids);
    const std::vector<int> &rids = g_perm_rids;

    for (auto &i : rids) {
        for (auto &j : rids) {
            if (i <= j) continue;
            if (pairUnchanged(5000, i, j, r_size)) continue;
            int ev0 = res.evaluated;

            _twoOptStar(solution->routes[i], solution->routes[j], res);
            recordPairScan(5000, i, j, ev0, res, r_size);
        }
    }

    if (!res.empty && res.score < accept_threshold_) {
        solution->twoOptStar(res.ri, res.rj, res.pi, res.pj);
        res.accepted = true;

        moveApplied(solution, res.ri, res.rj);
    }
    return res;
}

EvalResult Operator::operate(Solution *solution, int operate) {
    switch (operate) {
        case RELOCATE_1:
            return relocate(solution, 1);
        case SWAP_1_1:
            return swap(solution, 1, 1);
        case SWAP_1_2:
            return swap(solution, 1, 2);
        case SWAP_2_2:
            return swap(solution, 2, 2);
        case SWAP_2_3:
            return swap(solution, 2, 3);
        case SWAP_3_3:
            return swap(solution, 3, 3);
        case TWO_OPT_STAR:
            return twoOptStar(solution);
        case TWO_OPT_INTRA:
            return twoOptIntra(solution);
        default:
            return {};
    }
}
