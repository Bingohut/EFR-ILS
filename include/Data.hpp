#ifndef EFR_ILS_DATA_HPP
#define EFR_ILS_DATA_HPP

#include "FlatMatrix.hpp"
#include <chrono>
#include <limits>

#include <iostream>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <cmath>
#include "Config.hpp"
#include "Parameters.hpp"
#include "Random.hpp"
#include "Node.hpp"

class Data {
private:
    Parameters *params;
    void preprocessing(std::chrono::steady_clock::time_point deadline);
    void calculateDistance(std::chrono::steady_clock::time_point deadline);
    void calculateFeasibility(std::chrono::steady_clock::time_point deadline);
public:
    int nb_customers = 0;
    int min_vehicles = 0;
    int max_vehicles = std::numeric_limits<int>::max();
    double capacity = 0;
    double max_distance = 0;
    double min_distance = INF;
    double sum_distance = 0;
    double sum_time_distance = 0;
    double delivery_sum = 0;
    double pickup_sum = 0;
    double dispatch_cost = 0;
    // Per-distance cost factor for JD instances (set by the UNITCOST section).
    double unit_cost = 1.0;
    double std_dist_delta = 0;
    double dist_time_ratio = 0;

    bool symmetric = true;
    
    bool has_coordinates = true;

    bool monotone_load = true;

    bool file_dispatch = false;
    DataNode depot;
    std::vector<DataNode> nodes;
    FlatMatrix<double> distances;             
    FlatMatrix<double> time_distances;        
    std::vector<std::vector<bool>> feasibility_matrix;      
    Data(Parameters *_params);
    Data() = default;
    ~Data() = default;
    double depotDepartureTime() const { return depot.open_time + depot.service_time; }
    void read(std::chrono::steady_clock::time_point deadline =
                  std::chrono::steady_clock::time_point::max());

    void setDispatchCost(double value);
};

#endif 
