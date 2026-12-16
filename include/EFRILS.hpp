#ifndef EFR_ILS_HPP
#define EFR_ILS_HPP

#include "Searcher.hpp"
#include "EjectionPool.hpp"
#include <chrono>

// One owned incumbent plus temporary campaign/repair copies; a
// single-solution search (no population or multi-start loop).
class EFRILS {
private:
    Parameters *params;
    Data *data;
    Random *rng;
    Searcher searcher;
    EjectionPool ejector;
    // Budget t=0 anchor (main starts the clock before instance parsing);
    // every [BEST] line reports seconds elapsed from here.
    std::chrono::steady_clock::time_point run_start_;
    Solution *best_solution = nullptr;
    // Per-phase wall times and event counters, repeated in [SUMMARY] so a run
    // can be parsed without mining the phase lines.
    struct PhaseStats {
        double init_seconds = 0.0;
        double compress_seconds = 0.0;
        double polish_seconds = 0.0;
        long long campaigns = 0;
        long long walks = 0;
        long long escapes = 0;
    };
    PhaseStats phase_stats_;
    void adopt(Solution *candidate); // Consumes candidate, including rejection.
public:
    EFRILS(Random *rng, Parameters *parameters, Data *instance,
                    std::chrono::steady_clock::time_point run_start =
                        std::chrono::steady_clock::now());
    ~EFRILS() { delete best_solution; }
    EFRILS(const EFRILS &) = delete;
    EFRILS &operator=(const EFRILS &) = delete;
    void initialize();
    void run();
    const Solution &best() const { return *best_solution; }
    const PhaseStats &phaseStats() const { return phase_stats_; }
};

#endif
