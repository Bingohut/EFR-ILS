#include "Parameters.hpp"
#include "cmdline.h"
#include <cstdio>

Parameters::Parameters(int argc, char **argv) {
    cmdline::parser p;
    p.add<std::string>("instance_file", 0, "input instance path", true, "");
    p.add<std::string>("format", 0, "wc or jd", true, "");
    p.add<std::string>("output", 'o', "final solution path; parent directory must exist", false, "solution.txt");
    p.add<std::string>("initial_output", 0, "optional single initial solution output path", false, "");
    p.add<int>("seed", 'S', "fixed random seed", false, 1);
    p.add<double>("seconds", 'e', "wall budget including initialization", false, 20.0);
    p.add<double>("dispatch_cost", 'c', "coordinate-instance dispatch cost", false, 2000.0);
    p.add<double>("dispatch_override", 0, "override loaded dispatch, -1 keeps instance value", false, -1.0);
    p.add<double>("adjust_factor", 'u', "penalty adaptation (JD default .3, others .5)", false, .5);
    p.add<double>("compress_recovery_gap", 0, "positive recovery allowance as a fraction of the incumbent objective (default=0.02)", false, 0.02);
    p.add<int>("compress_failed_recovery", 0, "compression failed-campaign recovery: 0=discard stranded pool, 1=rebuild and search same-fleet solution", false, 1);
    p.add<double>("escape_accept_gap", 0, "fixed record-to-record travel allowance (fraction of total; 0=off)", false, 0.02);
    p.add<double>("init_raw_min_distance", 0, "raw-construction prefilter edge distance, 0=off", false, 20.0);
    p.add<double>("init_budget_share", 0, "initialization budget share, 0=off (first construction may use the global deadline)", false, 0.1);
    p.add<double>("compress_window_share", 0, "fraction of the wall budget available to the compression phase; polish uses the remainder (default=0.6)", false, 0.6);
    const std::vector<std::tuple<std::string, std::string, int *>> options = {
        {"walk_patience", "stagnation limit, 0=historical 500", &walk_patience},
        {"lahc_history", "initial/repair late acceptance history", &lahc_history},
        {"decrease_route_candidates", "maximum candidate victim routes", &decrease_route_candidates},
        {"eject_stall_floor", "f_max: consecutive failed campaigns before the stall handover", &eject_stall_floor},
        {"mrv_pool_max", "k_p: pool size up to which customers are ranked by feasible positions", &mrv_pool_max},
        {"ejection_pmax", "p_max: customer penalty threshold for early termination", &ejection_pmax},
        {"compress_recovery_basis", "recovery band basis: 0=total objective, 1=distance", &compress_recovery_basis},
        {"polish_lahc_history", "terminal late acceptance history", &polish_lahc_history},
        {"escape_repair_ms", "per-escape feasible reinsertion time cap in milliseconds", &escape_repair_ms},
        {"escape_size_menu_max", "truncate the escape route-count menu to r<=K, 0=auto cube-root", &escape_size_menu_max},
        {"stop_after_compress", "terminate the search at the compression-to-polish handover, 0/1", &stop_after_compress},
        {"compress_owns_window", "ablation: compress ignores the soft cap, the fleet floor and the stall handover and runs to the full deadline, 0/1", &compress_owns_window},
        {"polish_only", "ablation: skip the compression phase; polish runs from the initial solution with the full window, 0/1", &polish_only},
        {"escape_insert_mask", "bitmask of enabled insert arms (0 Regret, 1 Best, 2 Urgency, 3 Capacity, 4 Nearest, 5 Farthest, 6 Sweep), 127=all", &escape_insert_mask},
        {"escape_structure_mask", "bitmask of enabled structure templates (0 balanced25, 1 balanced50, 2 balanced75, 3 stair20_70, 4 alternating70_30, 5 exponential), 63=all", &escape_structure_mask},
        {"init_solutions", "number of improved RCRS seeds, best kept; -1=customers/10 (at least 1)", &init_solutions},
        {"escape_mode", "escape scheduling: 0=polish walks only, 1=burst after a walk that does not improve the best solution", &escape_mode},
        {"polish_walks", "polish walks: 0=escape episode stream only (ablation; requires escape_mode!=0), 1=walk/episode alternation", &polish_walks},
        {"escape_burst_episodes", "escape episodes per burst after a non-improving walk", &escape_burst_episodes},
        {"walk_neighborhood_mask", "bitmask of enabled walk neighborhoods (bit0=RELOCATE_1..bit7=TWO_OPT_INTRA), 255=all", &walk_neighborhood_mask}
    };
    for (const auto &option : options)
        p.add<int>(std::get<0>(option), 0, std::get<1>(option), false, *std::get<2>(option));
    p.parse_check(argc, argv);
    instance_file = p.get<std::string>("instance_file");
    output_file = p.get<std::string>("output");
    initial_file = p.get<std::string>("initial_output");
    const auto format = p.get<std::string>("format");
    if (format == "jd") dataset = "JD";
    else if (format == "wc") dataset = "WC";
    else throw std::invalid_argument("format must be wc or jd");
    if (instance_file.empty() || output_file.empty()) throw std::invalid_argument("input/output path is empty");
    if (instance_file == output_file || (!initial_file.empty() &&
        (initial_file == output_file || initial_file == instance_file)))
        throw std::invalid_argument("input, initial output, and final output must differ");
    const auto slash = instance_file.find_last_of("/\\");
    filename = instance_file.substr(slash == std::string::npos ? 0 : slash + 1);
    const auto dot = filename.find_last_of('.');
    if (dot != std::string::npos) filename.resize(dot);
    seed = p.get<int>("seed");
    max_running_time = p.get<double>("seconds");
    if (p.exist("init_budget_share"))
        init_budget_share = p.get<double>("init_budget_share");
    dispatch_cost = p.get<double>("dispatch_cost");
    dispatch_override = p.get<double>("dispatch_override");
    adjust_factor = p.exist("adjust_factor") ? p.get<double>("adjust_factor") : (dataset == "JD" ? .3 : .5);
    compress_recovery_gap = p.get<double>("compress_recovery_gap");
    compress_failed_recovery = p.get<int>("compress_failed_recovery");
    escape_accept_gap = p.get<double>("escape_accept_gap");
    init_raw_min_distance = p.get<double>("init_raw_min_distance");
    compress_window_share = p.get<double>("compress_window_share");
    for (const auto &option : options) *std::get<2>(option) = p.get<int>(std::get<0>(option));

    auto range = [](double value, double low, double high, const char *name) {
        if (!std::isfinite(value) || value < low || value > high)
            throw std::invalid_argument(std::string("invalid ") + name);
    };
    range(max_running_time, .001, 86400, "seconds");
    range(adjust_factor, .001, .999, "adjust_factor");
    range(dispatch_cost, 0, 1e12, "dispatch_cost");
    if (dispatch_override != -1) range(dispatch_override, 0, 1e12, "dispatch_override");
    range(compress_recovery_gap, 0.0, 0.10, "compress_recovery_gap");
    range(escape_accept_gap, 0, 0.10, "escape_accept_gap");
    range(escape_insert_mask, 1, 127, "escape_insert_mask");
    range(escape_burst_episodes, 1, 1000000, "escape_burst_episodes");
    range(compress_recovery_basis, 0, 1, "compress_recovery_basis");
    range(escape_structure_mask, 1, 63, "escape_structure_mask");
    range(compress_failed_recovery, 0, 1, "compress_failed_recovery");
    range(walk_patience, 0, 1000000, "walk_patience");
    range(lahc_history, 1, 1000000, "lahc_history");
    range(polish_lahc_history, 1, 1000000, "polish_lahc_history");
    range(decrease_route_candidates, 1, 1000000, "decrease_route_candidates");
    range(eject_stall_floor, 1, 1000000, "eject_stall_floor");
    range(mrv_pool_max, 1, 1000000, "mrv_pool_max");
    range(ejection_pmax, 1, 1000000, "ejection_pmax");
    range(escape_mode, 0, 1, "escape_mode");
    range(polish_walks, 0, 1, "polish_walks");
    if (polish_walks == 0 && escape_mode == 0)
        throw std::invalid_argument("polish_walks=0 requires escape_mode != 0");
    range(init_raw_min_distance, 0.0, 100.0, "init_raw_min_distance");
    range(init_solutions, -1, 1000, "init_solutions");
    range(init_budget_share, 0.0, 1.0, "init_budget_share");
    range(compress_window_share, 0.05, 0.95, "compress_window_share");
    range(escape_repair_ms, 1, 1000, "escape_repair_ms");
    range(escape_size_menu_max, 0, 1000, "escape_size_menu_max");
    range(stop_after_compress, 0, 1, "stop_after_compress");

    range(walk_neighborhood_mask, 1, 255, "walk_neighborhood_mask");
    for (const auto &path : {output_file, initial_file}) {
        if (path.empty()) continue;
        std::ifstream existing(path);
        if (existing.good())
            throw std::invalid_argument("refusing to overwrite existing file: " + path);
        std::ofstream check(path, std::ios::app);
        if (!check) throw std::invalid_argument("output parent must exist and be writable: " + path);
        check.close();
        // The path was absent above, so this only ever removes our own probe.
        std::remove(path.c_str());
    }
}

void Parameters::print() const {
    std::cout << std::setprecision(17) << "[CONFIG] solver=EFR-ILS"
              << " input=" << instance_file << " format=" << dataset << " seed=" << seed
              << " budget_seconds=" << max_running_time
              << " constructions=" << init_solutions
              << " construction=RCRS"
              << " init_raw_min_distance=" << init_raw_min_distance
              << " init_budget_share=" << init_budget_share
              << " compress_window_share=" << compress_window_share
              << " objective=total"
              << " compress_recovery_gap=" << compress_recovery_gap
              << " compress_failed_recovery=" << compress_failed_recovery
              << " eject_stall_floor=" << eject_stall_floor
              << " mrv_pool_max=" << mrv_pool_max
              << " ejection_pmax=" << ejection_pmax
              << " escape_repair_ms=" << escape_repair_ms
              << " escape_routes=cube_root"
              << " escape_structures=6_actual_routes"
              << " escape_insert_mask=" << escape_insert_mask
              << " escape_band=record_to_record"
              << " output=" << output_file << std::endl;
}
