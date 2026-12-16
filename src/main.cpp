#include "EFRILS.hpp"
#include "SolutionValidation.hpp"
#include <chrono>

int main(int argc, char **argv) {
    try {
        Parameters params(argc, argv);
        params.print();
        Random rng(params.seed);
        Data data(&params);
        // Start before parsing/preprocessing and construction. No free init.
        const auto start = std::chrono::steady_clock::now();
        const auto end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(params.max_running_time));
        data.read(end);
        const char *dispatch_source = data.file_dispatch ? "instance_file" : "dispatch_cost";
        if (params.dispatch_override >= 0) {
            data.setDispatchCost(params.dispatch_override);
            dispatch_source = "dispatch_override";
        }
        if (!std::isfinite(data.dispatch_cost) || data.dispatch_cost < 0)
            throw std::invalid_argument("dispatch cost must be finite and nonnegative");
        std::cout << "[EFFECTIVE_CONFIG] dispatch_cost=" << data.dispatch_cost
                  << " dispatch_source=" << dispatch_source
                  << " adjust_factor=" << params.adjust_factor
                  << " objective=total"
                  << std::endl;
        Solution::setContext(&rng, &params, &data);
        Route::setContext(&data);
        EFRILS solver(&rng, &params, &data, start);
        Searcher::setDeadline(end);
        solver.initialize();
        const double init_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();
        const int initial_vehicles = solver.best().nb_vehicle;
        if (!params.initial_file.empty()) {
            if (initial_vehicles <= data.max_vehicles) {
                solver.best().write(params.initial_file);
            } else {
                std::cout << "[INITIAL] output_skipped=vehicle_limit vehicles=" << initial_vehicles
                          << " max_vehicles=" << data.max_vehicles << std::endl;
            }
        }
        const double initial_distance = solver.best().cost;
        solver.run();
        if (!SolutionValidation::completeFeasible(solver.best(), data))
            throw std::runtime_error("Final solution failed complete-state validation");
        if (solver.best().nb_vehicle > data.max_vehicles)
            throw std::runtime_error("No complete feasible solution within the vehicle limit of "
                                     + std::to_string(data.max_vehicles));
        solver.best().write(params.output_file);
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        std::cout << std::setprecision(17) << "[SUMMARY] solver=EFR-ILS"
                  << " instance=" << params.filename << " seed=" << params.seed
                  << " vehicles=" << solver.best().nb_vehicle
                  << " distance=" << solver.best().cost
                  << " total=" << solver.best().total_cost
                  << " initial_vehicles=" << initial_vehicles
                  << " initial_distance=" << initial_distance
                  << " init_seconds=" << init_seconds << " elapsed=" << elapsed
                  << " phase_init_seconds=" << solver.phaseStats().init_seconds
                  << " phase_compress_seconds=" << solver.phaseStats().compress_seconds
                  << " phase_polish_seconds=" << solver.phaseStats().polish_seconds
                  << " campaigns=" << solver.phaseStats().campaigns
                  << " walks=" << solver.phaseStats().walks
                  << " escapes=" << solver.phaseStats().escapes
                  << " budget=" << params.max_running_time
                  << " construction_overrun=" << (init_seconds > params.max_running_time)
                  << " feasible=1 output=" << params.output_file << std::endl;
    } catch (const std::exception &e) {
        std::cerr << "[ERROR] " << e.what() << std::endl;
        return 1;
    }
    return 0;
}
