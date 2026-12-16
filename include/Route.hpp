#ifndef EFR_ILS_ROUTE_HPP
#define EFR_ILS_ROUTE_HPP

#include "FlatMatrix.hpp"

#include <iostream>
#include <sstream>
#include <iomanip>
#include "Data.hpp"

class Route {
private:
    static Data *data;
public:
    Node *head = nullptr;
    int size = 0;
    bool removed = false;
    bool tw_feasible = true;
    bool cap_feasible = true;
    double cost = 0;
    double reverse_time = 0;
    double max_load = 0;
    double overload = 0;
    std::vector<Node*> nodes;
    FlatMatrix<double> cost_matrix, in_load_matrix, out_load_matrix, max_load_matrix,
        open_time_matrix, close_time_matrix, duration_time_matrix, wait_time_matrix, reverse_time_matrix;

    FlatMatrix<double> rev_open_time_matrix, rev_close_time_matrix,
        rev_duration_time_matrix, rev_wait_time_matrix, rev_reverse_time_matrix,
        rev_out_load_matrix, rev_max_load_matrix;

    Route(DataNode &node);
    Route(const Route& route);
    Route() = default;
    ~Route();
    static void setContext(Data *data);
    void update();
    void updateMatrix();
    void insert(Node* node);                
    void insert(Node* pos, Node* node);     
    void insert(Node* prev, Node *next, SuperNode &node);
    void remove(Node *pos);                 
    void remove(SuperNode &node);           
};

#endif 
