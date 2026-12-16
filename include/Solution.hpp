#ifndef EFR_ILS_SOLUTION_HPP
#define EFR_ILS_SOLUTION_HPP

#include <vector>
#include <climits>
#include "Random.hpp"
#include "Config.hpp"
#include "Node.hpp"
#include "Route.hpp"
#include "Data.hpp"
#include "Parameters.hpp"
#include "Evaluation.hpp"
#include "Insertion.hpp"

class Solution {
private:
    static Random *random;
    static Parameters *params;
    static Data *data;
    Insertion insertor;
public:
    double cost = 0;
    double total_cost = 0;
    int nb_vehicle = 0;
    bool tw_feasible = true;
    bool cap_feasible = true;
    bool feasible = true;
    std::vector<Route*> routes {};
    Solution(const Solution &solution);
    Solution() = default;
    ~Solution();
    static void setContext(Random *_random, Parameters *_params, Data *_data);
    void update();
    bool betterThan(const Solution *solution) const;
    // Compare customer order within each route, ignoring route order.
    bool sameRouting(const Solution &other) const;
    void write(const std::string &path) const;
    void decreaseRoute();
    bool RCRS(std::chrono::steady_clock::time_point deadline);

    void relocate(Route* &r1, Route* &r2, SuperNode &node1, Node *node2);
    void swap(Route* &r1, Route* &r2, SuperNode &node1, SuperNode &node2);
    void twoOptStar(Route* &r1, Route* &r2, Node* node1, Node* node2);
    
    void twoOptIntra(Route* &route, Node *first, Node *last);
};

#endif 
