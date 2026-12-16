#ifndef EFR_ILS_SEARCHER_HPP
#define EFR_ILS_SEARCHER_HPP

#include <chrono>
#include <iostream>
#include <algorithm>
#include <climits>
#include <array>
#include <memory>
#include "Random.hpp"
#include "Parameters.hpp"
#include "Data.hpp"
#include "Solution.hpp"
#include "Operator.hpp"

class Searcher {
private:
    static Random *random;
    static Parameters *params;
    static Data *data;
    static std::chrono::steady_clock::time_point deadline_;
    Operator opt;
    std::vector<Neighborhood> neighborhoods;

public:

    Searcher();
    static void setContext(Random *_random, Parameters *_params, Data *_data);

    Solution *repairAndImprove(Solution *work);

    // Stop early when a non-null objective is beaten.
    Solution *neighborhoodWalk(Solution *solution, Solution *objective,
                  int lahc_history = 0, bool prefill = false);

    static void setDeadline(std::chrono::steady_clock::time_point deadline);
    static bool deadlinePassed();
    static std::chrono::steady_clock::time_point deadline();
};

#endif
