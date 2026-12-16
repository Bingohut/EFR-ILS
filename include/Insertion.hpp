#ifndef EFR_ILS_INSERTION_HPP
#define EFR_ILS_INSERTION_HPP
#include "Config.hpp"
#include "Random.hpp"
#include "Data.hpp"
#include "Evaluation.hpp"
#include <array>
#include <chrono>

struct FeasibleInsertionStats {
    enum Outcome { Complete, NoCompletion, Deadline } outcome = NoCompletion;
    int expanded = 0, backtracks = 0;
};

// Escape-only customer-selection policies:
//   Regret    largest position-based regret-2 first, best position
//   Best      globally cheapest customer based on its cheapest feasible position
// Other modes differ in which customer is placed first, where it lands, or both:
//   Nearest   lands next to the closest routed customer
//   Farthest  lands next to the farthest routed customer (forces a displacement)
//   Sweep     favors anchors with a similar polar angle around the depot
//   Capacity  favors feasible positions on routes with lower current peak load
//   Urgency   tightest closing time first, best position
enum class InsertMode : int {
    Regret = 0, Best = 1, Nearest = 2, Farthest = 3,
    Sweep = 4, Capacity = 5, Urgency = 6
};

// CLI mask and probe output use this order independently of the enum values.
inline constexpr std::array kInsertArmMode{
    InsertMode::Regret, InsertMode::Best, InsertMode::Urgency, InsertMode::Capacity,
    InsertMode::Nearest, InsertMode::Farthest, InsertMode::Sweep
};

class Insertion {
private:
    static Random *random;
    static Data *data;
public:
    static void setContext(Random *rng, Data *instance);
    // Greedy regret-2 repair. On timeout, nodes contains the still-detached customers.
    bool reinsert(std::vector<Route*> &routes, std::vector<Node*> &nodes,
                  std::chrono::steady_clock::time_point deadline =
                      std::chrono::steady_clock::time_point::max());
    // Escape-only bounded completion: strictly feasible, deadline-bounded; on
    // failure every placement is undone and the nodes stay detached.
    bool reinsertFeasible(std::vector<Route*> &routes, std::vector<Node*> &nodes,
                         InsertMode mode, std::chrono::steady_clock::time_point deadline,
                         FeasibleInsertionStats &stats,
                         bool diversify = false);
};
#endif
