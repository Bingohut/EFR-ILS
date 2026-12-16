#include "Searcher.hpp"
#include "SolutionValidation.hpp"

#include <chrono>
#include <cmath>
#include <utility>

Random *Searcher::random = nullptr;
Parameters *Searcher::params = nullptr;
Data *Searcher::data = nullptr;
std::chrono::steady_clock::time_point Searcher::deadline_ = std::chrono::steady_clock::time_point::max();

void Searcher::setDeadline(std::chrono::steady_clock::time_point deadline) {
    deadline_ = deadline;
}

bool Searcher::deadlinePassed() {

    return std::chrono::steady_clock::now() >= deadline_;
}

std::chrono::steady_clock::time_point Searcher::deadline() {
    return deadline_;
}

Searcher::Searcher() {
    neighborhoods =  {
        RELOCATE_1,
        SWAP_1_1,
        SWAP_1_2,
        SWAP_2_2,
        SWAP_2_3,
        SWAP_3_3,
        TWO_OPT_STAR,
        TWO_OPT_INTRA,
    };
}

void Searcher::setContext(Random *_random, Parameters *_params, Data *_data) {
    Searcher::random = _random;
    Searcher::data = _data;
    Searcher::params = _params;
    Operator::setContext(_random, _params, _data);
}

Solution *Searcher::repairAndImprove(Solution *solution) {
    std::unique_ptr<Solution> work(solution);
    if (!work || !SolutionValidation::completeConsistent(*work, *data))
        throw std::invalid_argument("repairAndImprove requires a complete consistent input solution");
    std::unique_ptr<Solution> best(new Solution(*work));
    if (!work->feasible) {
        work.reset(neighborhoodWalk(work.release(), best.get()));
        if (work->betterThan(best.get())) best.reset(new Solution(*work));

    }

    while (work->feasible && !deadlinePassed()) {
        const int before = work->nb_vehicle;
        work->decreaseRoute();

        if (work->feasible && work->nb_vehicle >= before) break;

        if (work->nb_vehicle < data->min_vehicles) {
            work->feasible = false;
            break;
        }
        if (work->betterThan(best.get())) {
            best.reset(new Solution(*work));
        } else {
            work.reset(neighborhoodWalk(work.release(), best.get()));
            if (work->betterThan(best.get())) best.reset(new Solution(*work));

        }
    }
    if (best->feasible) {

        best.reset(neighborhoodWalk(best.release(), nullptr));
    }
    if (!SolutionValidation::completeConsistent(*best, *data))
        throw std::runtime_error("repairAndImprove returned inconsistent coverage or flags");
    return best.release();
}

static bool cheapNeighborhood(int neighborhood) {

    return neighborhood == RELOCATE_1 || neighborhood == SWAP_1_1 ||
           neighborhood == TWO_OPT_STAR || neighborhood == TWO_OPT_INTRA;
}

Solution *Searcher::neighborhoodWalk(Solution *solution, Solution *objective,
                                     int lahc_history, bool prefill) {

    std::unique_ptr<Solution> work(solution);
    if (deadlinePassed()) return work.release();
    opt.init(solution->feasible);
    auto best_solution = std::make_unique<Solution>(*solution);
    bool improved = true;
    int stagnation = 0;
    int patience = params->walk_patience > 0 ? params->walk_patience : 500;
    int pass = 0;

    const int history = lahc_history > 0 ? lahc_history : params->lahc_history;
    const int interval = WALK_FULL_PASS_INTERVAL;
    const bool lahc = history > 0 && (!solution->feasible || objective == nullptr);
    std::vector<std::array<double, 3>> ring(lahc ? history : 1);
    int ring_pos = 0, ring_filled = 0;

    const int patience_walk = std::max(1, patience / 3);

    auto penalised = [&](const Solution *sol) {
        const double c = sol->total_cost;
        double r = 0, o = 0;
        for (auto *route : sol->routes) {
            r += route->reverse_time;
            o += route->overload;
        }
        double pen = c + opt.timeCoef() * data->dist_time_ratio * r
             + opt.loadCoef() * data->std_dist_delta * o / data->capacity;
        return pen;
    };

    if (lahc && prefill) {
        const double c = solution->total_cost;
        double r = 0, o = 0;
        for (auto *route : solution->routes) {
            r += route->reverse_time;
            o += route->overload;
        }
        ring.assign(ring.size(), {c, r, o});
        ring_filled = static_cast<int>(ring.size());
    }

    while (improved && stagnation < (lahc ? patience_walk : patience)
        && solution->nb_vehicle >= data->min_vehicles && !deadlinePassed()) {
        bool full_pass = (pass % interval == 0);
        bool improved_this_pass = false;
        auto actions = random->randomInts(neighborhoods.size());

        double late_cost = 0;
        bool has_late = false;

        bool walk_lahc = lahc && (objective == nullptr || !solution->feasible);

        opt.setLahcWalk(walk_lahc);

        double threshold = -PRECISION;
        if (walk_lahc && ring_filled == (int)ring.size()) {
            auto const &late = ring[ring_pos];
            const double curr_cost = penalised(solution);
            late_cost = late[0]
                + opt.timeCoef() * data->dist_time_ratio * late[1]
                + opt.loadCoef() * data->std_dist_delta * late[2] / data->capacity;
            has_late = true;
            threshold = std::max(-PRECISION, late_cost - curr_cost);
        }
        opt.setAcceptThreshold(threshold);

        for (auto &action : actions) {
            if (deadlinePassed()) break;
            const int op_index = static_cast<int>(neighborhoods[action]);
            // Bit k of walk_neighborhood_mask maps to enum value k.
            if (!(params->walk_neighborhood_mask >> op_index & 1)) continue;
            if (!full_pass && !cheapNeighborhood(neighborhoods[action])) continue;
            const EvalResult res = opt.operate(solution, neighborhoods[action]);
            improved_this_pass = res.accepted;

            if (objective != nullptr && solution->betterThan(objective)) {

                return work.release();
            }
            const bool best_was_feasible = best_solution->feasible;
            bool improved_best = false;
            if (solution->betterThan(best_solution.get())) {
                improved_best = true;
            } else if (!solution->feasible && !best_was_feasible) {
                double pen = penalised(solution);
                if (pen < penalised(best_solution.get()) - PRECISION) improved_best = true;
            }
            if (improved_best) {
                best_solution = std::make_unique<Solution>(*solution);
                stagnation = 0;

            } else {
                stagnation++;
            }
            if (improved_this_pass) break;
        }

        improved = full_pass ? improved_this_pass : true;

        if (walk_lahc) {
            const double curr_cost = solution->total_cost;
            double curr_rev = 0, curr_ovl = 0;
            for (auto *route : solution->routes) {
                curr_rev += route->reverse_time;
                curr_ovl += route->overload;
            }
            bool overwrite = true;
            if (has_late) {
                double late_cmp = late_cost;
                double curr_cmp = curr_cost
                    + opt.timeCoef() * data->dist_time_ratio * curr_rev
                    + opt.loadCoef() * data->std_dist_delta * curr_ovl / data->capacity;
                overwrite = curr_cmp < late_cmp;
            }
            if (overwrite)
                ring[ring_pos] = {curr_cost, curr_rev, curr_ovl};
            ring_pos = (ring_pos + 1) % (int)ring.size();
            if (ring_filled < (int)ring.size()) ++ring_filled;
        }

        opt.update(solution);
        pass++;
    }

    return best_solution.release();
}
