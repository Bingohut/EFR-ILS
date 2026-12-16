#ifndef EFR_ILS_PARAMETERS_HPP
#define EFR_ILS_PARAMETERS_HPP

#include "Config.hpp"
#include <array>

class Parameters {
public:
    std::string instance_file, output_file, initial_file;
    std::string dataset, filename;
    int seed = 1;
    double max_running_time = 20.0;
    // Share of the total wall budget for initialization. The first construction may
    // run up to the global deadline. Zero disables the phase cap.
    double init_budget_share = 0.1;
    // Target number of admitted RCRS seeds; nonpositive = max(1, customers/10).
    int init_solutions = -1;
    // Raw-construction prefilter: skip the improvement walk of a raw
    // construction within this edge-set distance of a seen one. 0 = off.
    double init_raw_min_distance = 20.0;
    double dispatch_cost = 2000.0;
    double dispatch_override = -1.0;
    double adjust_factor = 0.5;
    int walk_patience = 0, lahc_history = 100;
    // Escape pipeline: a route-count menu (1..ceil(N^(1/3)), drawn uniformly)
    // is followed by a per-route removal fraction drawn uniformly over the
    // episode-local structure-template classes, and the repair landing order
    // drawn uniformly over the enabled insertion arms (escape_insert_mask).
    int escape_repair_ms = 8;
    // Truncate the escape route-count menu to r <= this bound (0 = auto
    // cube-root sizing).
    int escape_size_menu_max = 0;
    // Terminate the search at the compression-to-polish handover; the
    // compression result becomes the final result.
    int stop_after_compress = 0;
    int compress_owns_window = 0;
    // Fraction of the wall budget available to the compression phase (soft
    // cap, counting initialization); the polish phase uses the remainder.
    double compress_window_share = 0.6;
    int polish_only = 0;
    // Escape scheduling: 0 = polish walks only; 1 = a burst after a walk
    // that does not improve the best solution.
    int escape_mode = 1;
    // Escape episodes per burst after a walk that does not improve the record.
    int escape_burst_episodes = 20;
    // 0 = skip polish walks and run the escape episode stream continuously
    // (requires escape_mode != 0); 1 = the default walk/episode alternation.
    int polish_walks = 1;
    // Record-to-record travel band as a fraction of the record's total cost.
    double escape_accept_gap = 0.02;
    // Insert-arm mask: bit a enables insertion arm a of kInsertArmMode
    // (0 Regret, 1 Best, 2 Urgency, 3 Capacity, 4 Nearest, 5 Farthest,
    // 6 Sweep); the repair landing order is drawn uniformly over the
    // enabled arms. 127 = all seven (the shipped default).
    int escape_insert_mask = 127;
    // Structure-template mask: bit a enables removal template a
    // (0 balanced25, 1 balanced50, 2 balanced75, 3 stair20_70,
    // 4 alternating70_30, 5 exponential). 63 = all six; an empty masked
    // menu discards the episode.
    int escape_structure_mask = 63;
    // Bitmask over the walk's 8 neighborhoods (bit k = enum value k:
    // RELOCATE_1, SWAP_1_1, SWAP_1_2, SWAP_2_2, SWAP_2_3, SWAP_3_3,
    // TWO_OPT_STAR, TWO_OPT_INTRA). 255 = all (the default).
    int walk_neighborhood_mask = 255;
    // Recovery allowance as a fraction of the incumbent total cost.
    double compress_recovery_gap = 0.02;
    // Recovery-band basis: 0 = total objective (default), 1 = distance only.
    int compress_recovery_basis = 0;
    // Switch for the compression-only failed-campaign recovery path.
    int compress_failed_recovery = 1;
    int decrease_route_candidates = 8;
    // f_max: consecutive failed campaigns before the stall handover.
    int eject_stall_floor = 8;
    // k_p: pool size up to which customers are ranked by feasible positions.
    int mrv_pool_max = 8;
    // p_max: customer penalty threshold for early termination.
    int ejection_pmax = 50;
    int polish_lahc_history = 100;
    Parameters() = default;
    Parameters(int argc, char **argv);
    void print() const;
};

#endif
