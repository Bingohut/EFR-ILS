#ifndef EFR_ILS_EJECTIONPOOL_HPP
#define EFR_ILS_EJECTIONPOOL_HPP

#include <chrono>
#include <string>
#include <utility>
#include "Config.hpp"
#include "Data.hpp"
#include "Route.hpp"
#include "Solution.hpp"

class Searcher;
class Parameters;

class EjectionPool {
private:
    static Random *random;
    static Parameters *params;
    static Data *data;
    std::vector<double> penalty_;
    std::vector<int> pool_;
    bool validate(const Solution *work) const;

    static bool evalSequence(const std::vector<int> &seq, bool stop_on_late,
                             double &tw, double &ovl, double &cost);

public:
    EjectionPool() = default;
    static void setContext(Random *_random, Parameters *_params, Data *_data);

    // One ejection-pool search campaign with failure recovery: rank the routes,
    // dissolve one victim route, then reinsert its customers. max_steps=0 keeps
    // the 2 x customers default;
    // recovery_reference anchors the recovery allowance (nullptr = the seed).
    Solution *searchWithFailureRecovery(const Solution *seed, Searcher *searcher,
                   std::chrono::steady_clock::time_point deadline,
                   int campaign = 1, double recovery_start_gap = 0.05,
                   long long max_steps = 0,
                   const Solution *recovery_reference = nullptr,
                   bool recover_failed_campaign = true,
                   bool distance_basis = false);

};

#endif
