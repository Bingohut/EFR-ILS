#include "SolutionValidation.hpp"
#include "Solution.hpp"

bool SolutionValidation::completeFeasible(const Solution &solution, const Data &data) {
    if (!solution.feasible || solution.nb_vehicle != static_cast<int>(solution.routes.size()))
        return false;
    std::vector<int> seen(data.nb_customers + 1, 0);
    int count = 0;
    for (const Route *route : solution.routes) {
        if (!route || !route->tw_feasible || !route->cap_feasible || route->removed)
            return false;
        for (const Node *node = route->head->next; node != route->head; node = node->next) {
            if (node->id < 1 || node->id > data.nb_customers || seen[node->id]++) return false;
            ++count;
        }
    }
    return count == data.nb_customers;
}

bool SolutionValidation::completeConsistent(const Solution &solution, const Data &data) {
    if (solution.nb_vehicle < 1 || solution.nb_vehicle != static_cast<int>(solution.routes.size())) return false;
    std::vector<int> seen(data.nb_customers + 1, 0);
    int count = 0;
    bool time_ok = true, load_ok = true;
    for (const Route *route : solution.routes) {
        if (!route || route->removed || route->size <= 1) return false;
        time_ok = time_ok && route->tw_feasible;
        load_ok = load_ok && route->cap_feasible;
        for (const Node *node = route->head->next; node != route->head; node = node->next) {
            if (node->id < 1 || node->id > data.nb_customers || seen[node->id]++) return false;
            ++count;
        }
    }
    return count == data.nb_customers && time_ok == solution.tw_feasible
        && load_ok == solution.cap_feasible && (time_ok && load_ok) == solution.feasible;
}
