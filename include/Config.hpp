#ifndef EFR_ILS_CONFIG_HPP
#define EFR_ILS_CONFIG_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

constexpr double PRECISION = 1e-6;

inline double capacityOverload(double load, double capacity) {
    const double excess = load - capacity;
    return excess <= PRECISION ? 0.0 : excess;
}

inline bool capacityFeasible(double load, double capacity) {
    return capacityOverload(load, capacity) == 0.0;
}

constexpr double INF = 1e10;
constexpr int WALK_FULL_PASS_INTERVAL = 3;
constexpr double EJECTION_PMAX = 50.0;
constexpr int EJECTION_SQUEEZE_MS = 100;
// Compression campaign step cap, as a fraction of the customer count.
constexpr int EJECTION_STEPS_FACTOR_NUMERATOR = 4;
constexpr int EJECTION_STEPS_FACTOR_DENOMINATOR = 2;
// Stall threshold: consecutive failed campaigns before compression hands the
// rest of the budget to polish.
constexpr int EJECT_STALL_FLOOR = 8;
constexpr int MRV_POOL_MAX = 8;
constexpr double ADAPT_K3_PEN = 10.0;

#endif
