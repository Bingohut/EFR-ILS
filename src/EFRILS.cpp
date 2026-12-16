#include "EFRILS.hpp"
#include "SolutionValidation.hpp"
#include "Insertion.hpp"
#include "RemovalStructureTemplates.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>

namespace {
using Edges = std::vector<std::pair<int, int>>;

Edges routeEdges(const Solution &solution) {
    Edges edges;
    for (const Route *route : solution.routes) {
        const Node *node = route->head;
        do {
            edges.emplace_back(node->id, node->next->id);
            node = node->next;
        } while (node != route->head);
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    return edges;
}

double edgeDistance(const Edges &a, const Edges &b) {
    size_t shared = 0;
    auto left = a.begin(), right = b.begin();
    while (left != a.end() && right != b.end()) {
        if (*left < *right) {
            ++left;
        } else if (*right < *left) {
            ++right;
        } else {
            ++shared;
            ++left;
            ++right;
        }
    }
    const size_t edge_count = std::max(a.size(), b.size());
    return edge_count == 0 ? 0.0 : 100.0 * (1.0 - static_cast<double>(shared) / edge_count);
}
} // namespace

EFRILS::EFRILS(Random *rng, Parameters *parameters, Data *instance,
                                 std::chrono::steady_clock::time_point run_start)
    : params(parameters), data(instance), rng(rng), run_start_(run_start) {
    Searcher::setContext(rng, params, data);
    EjectionPool::setContext(rng, params, data);
}

void EFRILS::initialize() {
    const auto init_begin = std::chrono::steady_clock::now();
    // Build improved RCRS seeds with a raw near-duplicate prefilter; the best
    // seed enters compression.
    const int target = params->init_solutions > 0
        ? params->init_solutions
        : std::max(1, data->nb_customers / 10);
    const int max_attempts = 100 * target;
    const int max_prefilter_skips = 20 * target;
    const auto hard_deadline = Searcher::deadline();
    const auto init_budget = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(params->max_running_time * params->init_budget_share));
    const auto init_deadline = params->init_budget_share > 0.0
        ? std::min(hard_deadline, run_start_ + init_budget) : hard_deadline;
    std::cout << "[PHASE_BEGIN] phase=init budget_seconds="
              << std::chrono::duration<double>(init_deadline - init_begin).count()
              << " target_solutions=" << target << std::endl;
    std::unique_ptr<Solution> best;
    std::vector<Edges> raw_edges;
    int attempts = 0, accepted = 0, prefilter_skips = 0;
    while (accepted < target && attempts < max_attempts) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= hard_deadline || (accepted > 0 && now >= init_deadline)) break;
        // The first construction may use the global deadline to obtain a feasible seed.
        const auto construction_deadline = accepted == 0 ? hard_deadline : init_deadline;
        const auto slice_end = std::min(init_deadline, now + (hard_deadline - now) / (target - accepted));
        ++attempts;
        auto solution = std::make_unique<Solution>();
        if (!solution->RCRS(construction_deadline)) break;
        bool skip_search = false;
        if (params->init_raw_min_distance > 0.0
            && prefilter_skips < max_prefilter_skips) {
            auto edges = routeEdges(*solution);
            for (const auto &seed : raw_edges) {
                if (edgeDistance(edges, seed) < params->init_raw_min_distance) {
                    skip_search = true;
                    break;
                }
            }
            if (!skip_search) raw_edges.push_back(std::move(edges));
        }
        if (skip_search) {
            ++prefilter_skips;
            continue;
        }
        if (std::chrono::steady_clock::now() < slice_end) {
            Searcher::setDeadline(slice_end);
            solution.reset(searcher.repairAndImprove(solution.release()));
        }
        if (!SolutionValidation::completeFeasible(*solution, *data))
            throw std::runtime_error("Initialization did not return a complete feasible solution");
        ++accepted;
        const bool found_better = best == nullptr || solution->betterThan(best.get());
        if (found_better) {
            best.reset(solution.release());
            std::cout << "[BEST] t=" << std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - run_start_).count()
                      << " vehicles=" << best->nb_vehicle
                      << " distance=" << best->cost
                      << " total=" << best->total_cost << std::endl;
        }
    }
    Searcher::setDeadline(hard_deadline);
    if (best == nullptr)
        throw std::runtime_error("Initialization deadline passed before any complete feasible solution was produced");
    best_solution = best.release();
    std::cout << "[BEST] t=" << std::chrono::duration<double>(
            std::chrono::steady_clock::now() - run_start_).count()
              << " vehicles=" << best_solution->nb_vehicle
              << " distance=" << best_solution->cost
              << " total=" << best_solution->total_cost << std::endl;
    std::cout << "[PHASE_END] phase=init seconds="
              << std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - init_begin).count()
              << " attempts=" << attempts << " accepted=" << accepted
              << " prefilter_skips=" << prefilter_skips
              << " vehicles=" << best_solution->nb_vehicle
              << " distance=" << best_solution->cost
              << " total=" << best_solution->total_cost << std::endl;
    phase_stats_.init_seconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - init_begin).count();
}

void EFRILS::adopt(Solution *candidate) {

    std::unique_ptr<Solution> owned(candidate);
    if (owned && owned->betterThan(best_solution)) {
        delete best_solution;
        best_solution = owned.release();
        std::cout << "[BEST] t=" << std::chrono::duration<double>(
                std::chrono::steady_clock::now() - run_start_).count()
                  << " vehicles=" << best_solution->nb_vehicle
                  << " distance=" << best_solution->cost
                  << " total=" << best_solution->total_cost << std::endl;
    }
}

void EFRILS::run() {

    if (best_solution == nullptr || !best_solution->feasible) return;

    auto runElapsed = [&]() {
        return std::chrono::duration<double>(
            std::chrono::steady_clock::now() - run_start_).count();
    };

    const auto global_deadline = Searcher::deadline();
    // The soft cutoff includes reading and initialization in the total budget.
    const auto compress_soft_cap = run_start_
        + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              (global_deadline - run_start_) * params->compress_window_share);

    best_solution->update();

    int route_count_max = std::max(1, static_cast<int>(
        std::ceil(std::cbrt(static_cast<double>(std::max(1, data->nb_customers))))));
    if (params->escape_size_menu_max > 0)
        route_count_max = std::min(route_count_max, params->escape_size_menu_max);

    const unsigned insert_mask = static_cast<unsigned>(params->escape_insert_mask);
    std::vector<InsertMode> enabled_insert_modes;
    for (size_t arm = 0; arm < kInsertArmMode.size(); ++arm) {
        if ((insert_mask >> arm) & 1u)
            enabled_insert_modes.push_back(kInsertArmMode[arm]);
    }
    Insertion feasible_insertor;
    std::unique_ptr<Solution> escape_base;
    auto selectStructureRoutes = [&](const Solution *sol, int r, std::vector<int> &selected) {
        selected.clear();
        for (size_t i=0;i<sol->routes.size();++i) {
            const int m=sol->routes[i]->size-1;
            const int cap=static_cast<int>(3LL*m/4);
            if (cap>=1) selected.push_back(static_cast<int>(i));
        }
        if (r < 1 || r > static_cast<int>(selected.size())) {
            selected.clear();
            return std::vector<std::pair<int,int>>{};
        }
        rng->shuffle(selected);
        selected.resize(r);
        std::vector<std::pair<int,int>> cap_len;
        cap_len.reserve(r);
        for (int index:selected) {
            const int m=sol->routes[index]->size-1;
            const int cap=static_cast<int>(3LL*m/4);
            cap_len.emplace_back(cap,m);
        }
        return cap_len;
    };
    auto escapeEpisode = [&](const Solution *source, InsertMode insert, int r,
                              const std::vector<int> &route_indices,
                              const std::vector<int> &take) -> Solution * {
        if (source == nullptr || source->nb_vehicle < 1) return nullptr;
        if (static_cast<int>(route_indices.size())!=r || take.size()!=route_indices.size()) return nullptr;
        if(take.empty())return nullptr;
        const int take_sum=std::accumulate(take.begin(),take.end(),0);
        if(take_sum<1)return nullptr;

        auto buildRemovalSet = [&](std::vector<int> &ids) {
            ids.clear();
            for (size_t slot=0;slot<route_indices.size();++slot) {
                const Route *route=source->routes[route_indices[slot]];
                const int m=route->size-1;
                const int cap=static_cast<int>(3LL*m/4);
                if (take[slot]<1 || take[slot]>cap) return false;
                std::vector<const Node*> nodes;
                for (Node *node=route->head->next;node!=route->head;node=node->next) nodes.push_back(node);
                rng->shuffle(nodes);
                for (int i=0;i<take[slot];++i) ids.push_back(nodes[i]->id);
            }
            return static_cast<int>(ids.size())==take_sum;
        };

        std::vector<int> selected_ids;
        if (!buildRemovalSet(selected_ids)) return nullptr;

        if (Searcher::deadlinePassed()) return nullptr;
        auto candidate = std::make_unique<Solution>(*source);
        std::vector<Node *> removed;
        removed.reserve(selected_ids.size());
        try {
            for (int id : selected_ids) {
                Node *found = nullptr;
                Route *owner = nullptr;
                for (Route *route : candidate->routes) {
                    for (Node *node = route->head->next; node != route->head; node = node->next) {
                        if (node->id == id) { found = node; owner = route; break; }
                    }
                    if (found != nullptr) break;
                }
                if (found == nullptr || owner == nullptr)
                    throw std::runtime_error("removed customer missing");
                Node *copy = new Node(static_cast<const DataNode &>(*found));
                owner->remove(found);
                delete found;
                removed.push_back(copy);
            }
            for (Route *route : candidate->routes) route->update();

            const auto repair_deadline = std::min(Searcher::deadline(),
                std::chrono::steady_clock::now() + std::chrono::milliseconds(params->escape_repair_ms));
            FeasibleInsertionStats stats;
            if (!feasible_insertor.reinsertFeasible(candidate->routes, removed,
                                                    insert, repair_deadline, stats, true)) {
                for (Node *node : removed) delete node;
                return nullptr;
            }
            candidate->update();
            if (!SolutionValidation::completeFeasible(*candidate, *data)
                || routeEdges(*candidate) == routeEdges(*source)) return nullptr;
            return candidate.release();
        } catch (...) {
            for (Node *node : removed) {
                bool owned = false;
                for (Route *route : candidate->routes) {
                    for (Node *resident = route->head->next; resident != route->head; resident = resident->next)
                        if (resident == node) { owned = true; break; }
                    if (owned) break;
                }
                if (!owned) delete node;
            }
            throw;
        }
    };
    // ---- escape scheduling -------------------------------------------------
    long long polish_walks = 0, polish_walk_improved = 0;
    long long escape_episodes = 0, escape_repairs = 0, escape_improved = 0;
    long long escape_base_accepted = 0;
    auto polishWithEscape = [&]() {
        const bool escape_on = params->escape_mode != 0 && !enabled_insert_modes.empty();
        int burst_left = 0;
        while (!Searcher::deadlinePassed()) {
            const bool run_escape = escape_on
                && (params->polish_walks == 0 || burst_left > 0);

            if (!run_escape) {
                ++polish_walks;
                Solution *polished = searcher.neighborhoodWalk(
                    new Solution(*best_solution), nullptr, params->polish_lahc_history, true);
                const bool walk_improved = polished->betterThan(best_solution);
                adopt(polished);
                if (walk_improved) {
                    ++polish_walk_improved;
                    std::cout << "[POLISH] event=walk_improved t=" << runElapsed()
                              << " vehicles=" << best_solution->nb_vehicle
                              << " distance=" << best_solution->cost
                              << " total=" << best_solution->total_cost << std::endl;
                }
                if (escape_on && !walk_improved) {
                    burst_left = std::max(1, params->escape_burst_episodes);
                    std::cout << "[ESCAPE] event=burst_begin t=" << runElapsed()
                              << " episodes=" << burst_left << std::endl;
                }
                continue;
            }

            if (!Searcher::deadlinePassed()) {
                const int remove_r = rng->randomInt(route_count_max) + 1;
                if (!escape_base) escape_base.reset(new Solution(*best_solution));

                const double accept_gap = std::max(0.0, params->escape_accept_gap);
                if (escape_base->total_cost
                    > best_solution->total_cost*(1.0+accept_gap) + PRECISION) {
                    escape_base.reset(new Solution(*best_solution));
                }
                std::vector<int> structure_routes;
                const auto structure_caps =
                    selectStructureRoutes(escape_base.get(), remove_r, structure_routes);
                const unsigned structure_mask=static_cast<unsigned>(params->escape_structure_mask);
                const auto structure_actions=structure_mask==63u
                    ? RemovalStructureTemplates::actions(structure_caps)
                    : RemovalStructureTemplates::actions(structure_caps).masked(structure_mask);
                int structure_template;
                {
                    const int k=static_cast<int>(structure_actions.classes.size());
                    double remaining=rng->randomDouble(0.0,1.0)*k;
                    structure_template=structure_actions.classes.empty()
                        ? -1 : structure_actions.classes.back();
                    for (int rep : structure_actions.classes) {
                        remaining-=1.0;
                        if (remaining<=0.0) { structure_template=rep; break; }
                    }
                }
                if (structure_template < 0) {
                    if (burst_left > 0) --burst_left;
                    continue;
                }
                const int insert_index = rng->randomInt(static_cast<int>(enabled_insert_modes.size()));
                ++escape_episodes;
                std::unique_ptr<Solution> escaped(escapeEpisode(escape_base.get(),
                    enabled_insert_modes[insert_index], remove_r,
                    structure_routes, structure_actions.take[structure_template]));
                if (escaped) {
                    ++escape_repairs;
                    escaped.reset(searcher.neighborhoodWalk(escaped.release(), nullptr,
                        params->polish_lahc_history, true));
                    if (escaped->betterThan(best_solution)) {
                        ++escape_improved;
                        adopt(escaped.release());
                        std::cout << "[ESCAPE] event=record_improved t=" << runElapsed()
                                  << " episodes=" << escape_episodes
                                  << " vehicles=" << best_solution->nb_vehicle
                                  << " distance=" << best_solution->cost
                                  << " total=" << best_solution->total_cost << std::endl;
                        escape_base.reset(new Solution(*best_solution));
                        burst_left = 0;
                        continue;
                    }
                    // The base can move within the current record-to-record band.
                    if (escaped->feasible && accept_gap > 0.0
                        && escaped->total_cost <= best_solution->total_cost * (1.0 + accept_gap)) {
                        ++escape_base_accepted;
                        escape_base = std::move(escaped);
                    }
                }
                if (burst_left > 0) --burst_left;
            }

        }
    };

    // ---- phase: compression -------------------------------------------------
    if (!params->polish_only) {
        const auto compress_begin = std::chrono::steady_clock::now();
        std::cout << "[PHASE_BEGIN] phase=compress start_v=" << best_solution->nb_vehicle
                  << " start_d=" << best_solution->cost
                  << " budget_seconds="
                  << std::chrono::duration<double>(global_deadline - compress_begin).count()
                  << " soft_cap_seconds="
                  << std::chrono::duration<double>(compress_soft_cap - compress_begin).count()
                  << " owns_window=" << params->compress_owns_window << std::endl;
        auto compression_seed = std::make_unique<Solution>(*best_solution);
        int campaigns = 0;
        int stage_fails = 0;
        long long fleet_cuts = 0, same_fleet_improvements = 0, recovery_seeds = 0;
        long long campaign_improved = 0, campaign_failed = 0;
        const char *stop_reason = "deadline";
        while (!Searcher::deadlinePassed()) {
            // Stop opening new campaigns at the soft cap.
            if (!params->compress_owns_window
                && std::chrono::steady_clock::now() >= compress_soft_cap) {
                stop_reason = "soft_cap";
                break;
            }
            const int seed_vehicles = compression_seed->nb_vehicle;
            if (seed_vehicles <= 1
                || (!params->compress_owns_window && seed_vehicles - 1 < data->min_vehicles)) {
                stop_reason = "fleet_floor";
                break;
            }
            ++campaigns;
            std::cout << "[CAMPAIGN] index=" << campaigns << " decision=attempt_start"
                      << " seed_v=" << compression_seed->nb_vehicle
                      << " seed_d=" << compression_seed->cost
                      << " t=" << runElapsed() << std::endl;
            const auto campaign_begin = std::chrono::steady_clock::now();
            const int best_before = best_solution->nb_vehicle;

            std::unique_ptr<Solution> candidate(ejector.searchWithFailureRecovery(compression_seed.get(), &searcher,
                global_deadline, campaigns, params->compress_recovery_gap, /*max_steps=*/0,
                best_solution, params->compress_failed_recovery != 0,
                params->compress_recovery_basis != 0));
            const double campaign_seconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - campaign_begin).count();
            if (candidate && candidate->betterThan(best_solution)) {
                const bool fleet_cut = candidate->nb_vehicle < best_before;
                const int candidate_v = candidate->nb_vehicle;
                const double candidate_d = candidate->cost;
                adopt(candidate.release());
                compression_seed.reset(new Solution(*best_solution));
                stage_fails = 0;
                ++campaign_improved;
                if (fleet_cut) ++fleet_cuts; else ++same_fleet_improvements;
                std::cout << "[CAMPAIGN] index=" << campaigns << " decision=adopted"
                          << " outcome=" << (fleet_cut ? "fleet_cut" : "same_fleet")
                          << " result_v=" << candidate_v << " result_d=" << candidate_d
                          << " seconds=" << campaign_seconds << std::endl;
            } else if (candidate && candidate->feasible
                && (params->compress_recovery_basis != 0
                        ? static_cast<double>(candidate->cost)
                                <= best_solution->cost * (1.0 + params->compress_recovery_gap) + PRECISION
                        : candidate->total_cost <= best_solution->total_cost
                    * (1.0 + params->compress_recovery_gap) + PRECISION)
                && !candidate->sameRouting(*compression_seed)) {
                const int candidate_v = candidate->nb_vehicle;
                const double candidate_d = candidate->cost;
                compression_seed = std::move(candidate);
                stage_fails = 0;
                ++recovery_seeds;
                std::cout << "[CAMPAIGN] index=" << campaigns << " decision=recovery_seed"
                          << " result_v=" << candidate_v << " result_d=" << candidate_d
                          << " seconds=" << campaign_seconds << std::endl;
            } else {
                ++stage_fails;
                ++campaign_failed;
                std::cout << "[CAMPAIGN] index=" << campaigns << " decision=failed"
                          << " stage_fails=" << stage_fails
                          << " seconds=" << campaign_seconds << std::endl;
                if (stage_fails >= params->eject_stall_floor
                    && !params->compress_owns_window) {
                    stop_reason = "stall";
                    break;
                }
            }
        }
        std::cout << "[PHASE_END] phase=compress seconds="
                  << std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - compress_begin).count()
                  << " campaigns=" << campaigns
                  << " adopted=" << campaign_improved
                  << " fleet_cuts=" << fleet_cuts
                  << " same_fleet=" << same_fleet_improvements
                  << " recovery_seeds=" << recovery_seeds
                  << " failed=" << campaign_failed
                  << " handover=" << stop_reason
                  << " final_v=" << best_solution->nb_vehicle
                  << " final_d=" << best_solution->cost << std::endl;
        phase_stats_.compress_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - compress_begin).count();
        phase_stats_.campaigns = campaigns;
    }

    if (!params->stop_after_compress) {
        const auto polish_begin = std::chrono::steady_clock::now();
        std::cout << "[PHASE_BEGIN] phase=polish start_v=" << best_solution->nb_vehicle
                  << " start_d=" << best_solution->cost
                  << " budget_seconds="
                  << std::chrono::duration<double>(global_deadline - polish_begin).count()
                  << std::endl;
        polishWithEscape();
        std::cout << "[PHASE_END] phase=polish seconds="
                  << std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - polish_begin).count()
                  << " walks=" << polish_walks
                  << " walk_improved=" << polish_walk_improved
                  << " escapes=" << escape_episodes
                  << " escape_repairs=" << escape_repairs
                  << " escape_improved=" << escape_improved
                  << " escape_base_accepted=" << escape_base_accepted
                  << " final_v=" << best_solution->nb_vehicle
                  << " final_d=" << best_solution->cost << std::endl;
        phase_stats_.polish_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - polish_begin).count();
        phase_stats_.walks = polish_walks;
        phase_stats_.escapes = escape_episodes;
    }
    best_solution->update();

    std::cout << "[BEST] t=" << runElapsed()
              << " vehicles=" << best_solution->nb_vehicle
              << " distance=" << best_solution->cost
              << " total=" << best_solution->total_cost << std::endl;
}
