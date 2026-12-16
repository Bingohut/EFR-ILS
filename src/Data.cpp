#include <algorithm>

#include "Data.hpp"

Data::Data(Parameters *_params) {
    this->params = _params;
    this->dispatch_cost = _params->dispatch_cost;
    this->unit_cost = 1.0;
}

static void checkReadDeadline(std::chrono::steady_clock::time_point deadline) {
    if (std::chrono::steady_clock::now() >= deadline)
        throw std::runtime_error("Time budget expired while reading or preprocessing the instance");
}

static double readJDCost(const std::string &line, const std::string &field) {
    const auto separator = line.find(':');
    std::istringstream input(separator == std::string::npos ? "" : line.substr(separator + 1));
    double value;
    if (!(input >> value) || !(input >> std::ws).eof())
        throw std::runtime_error("Malformed JD " + field);
    if (!std::isfinite(value) || value < 0)
        throw std::invalid_argument(field + " must be finite and nonnegative");
    return value;
}

void Data::read(std::chrono::steady_clock::time_point deadline) {
    checkReadDeadline(deadline);
    int header_fleet = 0;
    const std::string &dataset = params->dataset;
    if (dataset == "WC") {

        std::ifstream file(params->instance_file);
        if (!file.is_open()) {
            throw std::runtime_error("cannot open instance file: " + params->instance_file);
        }
        std::string line;
        int line_id = 0;
        int id = 0;
        while (std::getline(file, line)) {
            checkReadDeadline(deadline);
            if (line_id == 4) {
                std::istringstream iss(line);
                if (!(iss >> nb_customers >> header_fleet >> capacity))
                    throw std::runtime_error("Malformed WC fleet/capacity header");
            }
            if (line_id >= 9 && line_id <= 9 + nb_customers) {
                std::istringstream iss(line);
                std::string placeholder;
                double x, y, delivery, pickup, open_time, close_time, service_time;
                if (!(iss >> placeholder >> x >> y >> delivery >> pickup >> open_time >> close_time >> service_time))
                    throw std::runtime_error("Malformed WC customer row");
                DataNode node(id++, x, y, delivery, pickup, open_time, close_time, service_time);
                nodes.emplace_back(node);
            }
            ++line_id;
        }
        file.close();
        if (nodes.empty()) {
            throw std::runtime_error("no nodes parsed from instance file: " + params->instance_file);
        }
        depot = nodes[0];
    } else if (dataset == "JD") {
        has_coordinates = false;

        bool has_unit_cost = false;
        std::ifstream file(params->instance_file);
        if (!file.is_open()) {
            throw std::runtime_error("cannot open instance file: " + params->instance_file);
        }
        std::string line;
        while (std::getline(file, line)) {
            checkReadDeadline(deadline);
            std::istringstream iss(line);
            std::string tag;
            double value = 0;
            iss >> tag;
            const auto key = tag.substr(0, tag.find(':'));
            if (tag == "DIMENSION") {
                iss >> tag >> value;
                nb_customers = static_cast<int>(value) - 1;
            } else if (tag == "VEHICLES") {
                iss >> tag >> value;
                header_fleet = static_cast<int>(value);
            } else if (key == "DISPATCHINGCOST") {
                if (file_dispatch) throw std::runtime_error("Duplicate JD DISPATCHINGCOST");
                dispatch_cost = readJDCost(line, "dispatch cost");
                file_dispatch = true;
            } else if (key == "UNITCOST") {
                if (has_unit_cost) throw std::runtime_error("Duplicate JD UNITCOST");
                unit_cost = readJDCost(line, "unit cost");
                has_unit_cost = true;
            } else if (tag == "CAPACITY") {
                iss >> tag >> value;
                capacity = value;
            }
            if (tag == "NODE_SECTION") {
                if (nb_customers < 1 || !nodes.empty())
                    throw std::runtime_error("invalid DIMENSION or duplicate NODE_SECTION");
                int count = 0;
                while (count < nb_customers + 1 && std::getline(file, line)) {
                    checkReadDeadline(deadline);
                    std::istringstream nss(line);
                    std::string token;
                    std::vector<std::string> tokens;
                    while (std::getline(nss, token, ',')) tokens.push_back(token);
                    if (tokens.size() < 6) continue;
                    const int id = std::stoi(tokens[0]);
                    if (id != count)
                        throw std::runtime_error("JD nodes must be complete and numbered 0..DIMENSION-1");
                    const double delivery = std::stod(tokens[1]);
                    const double pickup = std::stod(tokens[2]);
                    const double open_time = std::stod(tokens[3]);
                    const double close_time = std::stod(tokens[4]);
                    const double service_time = std::stod(tokens[5]);
                    nodes.emplace_back(DataNode(id, 0, 0, delivery, pickup, open_time, close_time, service_time));
                    count++;
                }
                if (count != nb_customers + 1)
                    throw std::runtime_error("truncated NODE_SECTION");
            }
            if (tag == "DISTANCETIME_SECTION") {
                if (!file_dispatch || !has_unit_cost)
                    throw std::runtime_error("JD DISPATCHINGCOST and UNITCOST must precede DISTANCETIME_SECTION");
                if (nb_customers < 1 || nodes.size() != static_cast<size_t>(nb_customers + 1) || !distances.empty())
                    throw std::runtime_error("invalid nodes or duplicate DISTANCETIME_SECTION");
                distances.resize(nb_customers + 1);
                time_distances.resize(nb_customers + 1);
                const size_t dimension = static_cast<size_t>(nb_customers) + 1;
                std::vector<unsigned char> seen(dimension * dimension, 0);
                size_t off_diagonal = 0, matrix_rows = 0;
                while (std::getline(file, line)) {
                    if (matrix_rows++ % 1024 == 0) checkReadDeadline(deadline);
                    if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
                    const size_t first = line.find_first_not_of(" \t\r");
                    if (first == line.find("EOF") || first == line.find("DEPOT_SECTION")) break;
                    std::istringstream dss(line);
                    std::string token;
                    std::vector<std::string> tokens;
                    while (std::getline(dss, token, ',')) tokens.push_back(token);
                    if (tokens.size() != 4)
                        throw std::runtime_error("malformed DISTANCETIME_SECTION row");
                    const int i = std::stoi(tokens[0]), j = std::stoi(tokens[1]);
                    if (i < 0 || j < 0 || i >= static_cast<int>(dimension) || j >= static_cast<int>(dimension))
                        throw std::runtime_error("JD matrix index outside DIMENSION");
                    const size_t index = static_cast<size_t>(i) * dimension + j;
                    if (seen[index]++) throw std::runtime_error("duplicate JD matrix entry");
                    const double distance = std::stod(tokens[2]) * unit_cost;
                    const double travel = std::stod(tokens[3]);
                    if (!std::isfinite(distance) || !std::isfinite(travel) || distance < 0 || travel < 0)
                        throw std::runtime_error("invalid JD distance/time value");
                    if (i == j) {
                        if (distance != 0 || travel != 0)
                            throw std::runtime_error("JD diagonal distance/time must be zero");
                        continue;
                    }
                    distances[i][j] = distance;
                    time_distances[i][j] = travel;
                    sum_distance += distance;
                    sum_time_distance += travel;
                    max_distance = std::max(max_distance, distance);
                    min_distance = std::min(min_distance, distance);
                    ++off_diagonal;
                }
                if (off_diagonal != dimension * (dimension - 1))
                    throw std::runtime_error("incomplete DISTANCETIME_SECTION");

                symmetric = false;
            }
        }
        file.close();
        if (nodes.size() != static_cast<size_t>(nb_customers + 1) || distances.empty()) {
            throw std::runtime_error("Incomplete JD instance file: " + params->instance_file);
        }
        depot = nodes[0];
    } else {
        throw std::invalid_argument("dataset must be WC or JD");
    }
    if (nb_customers < 1 || nodes.size() != static_cast<size_t>(nb_customers + 1)
        || !std::isfinite(capacity) || capacity <= 0 || header_fleet < 1)
        throw std::runtime_error("Invalid customer count, capacity, or fleet header");
    if (dataset == "WC") max_vehicles = header_fleet;
    for (int i = 0; i <= nb_customers; ++i) {
        const auto &node = nodes[i];
        if (node.id != i || !std::isfinite(node.delivery) || !std::isfinite(node.pickup)
            || !std::isfinite(node.open_time) || !std::isfinite(node.close_time)
            || !std::isfinite(node.service_time) || !std::isfinite(node.x)
            || !std::isfinite(node.y) || node.delivery < 0 || node.pickup < 0
            || node.service_time < 0 || node.open_time > node.close_time)
            throw std::runtime_error("Invalid or noncontiguous customer row");
    }
    preprocessing(deadline);
    checkReadDeadline(deadline);
}

void Data::preprocessing(std::chrono::steady_clock::time_point deadline) {
    calculateDistance(deadline);
    calculateFeasibility(deadline);

    for (int i = 1; i < nb_customers + 1; i++) {
        delivery_sum += nodes[i].delivery;
        pickup_sum += nodes[i].pickup;
    }
    monotone_load = pickup_sum <= PRECISION;

    dist_time_ratio = sum_time_distance > PRECISION ? sum_distance / sum_time_distance : 1.0;
    std_dist_delta = 2 * max_distance - min_distance;

    // Capacity tolerance applies to each route. Leave room for rounding
    // because demands are summed in a different order during route evaluation.
    const double total_load = std::max(delivery_sum, pickup_sum);
    const double route_load_limit = std::nextafter(capacity + PRECISION,
        std::numeric_limits<double>::infinity());
    const double summation_roundoff =
        4.0 * nb_customers * std::numeric_limits<double>::epsilon();
    const double fleet_bound = std::isfinite(total_load)
        ? std::ceil(total_load / route_load_limit * (1.0 - summation_roundoff))
        : 0.0;
    min_vehicles = static_cast<int>(std::min(fleet_bound, static_cast<double>(nb_customers)));
}

void Data::setDispatchCost(double value) {
    dispatch_cost = value;
}

void Data::calculateDistance(std::chrono::steady_clock::time_point deadline) {
    
    if (distances.empty()) {
        distances.resize(nb_customers + 1);
        time_distances.resize(nb_customers + 1);
        for (int i = 0; i < nb_customers + 1; i++) {
            checkReadDeadline(deadline);
            for (int j = i + 1; j < nb_customers + 1; j++) {
                double dist = sqrt(pow(nodes[i].x - nodes[j].x, 2) + pow(nodes[i].y - nodes[j].y, 2));
                distances[i][j] = dist;
                distances[j][i] = dist;
                time_distances[i][j] = dist;
                time_distances[j][i] = dist;
                sum_distance += dist;
                sum_time_distance += dist;
                if (dist > max_distance) {
                    max_distance = dist;
                }
                if (dist < min_distance) {
                    min_distance = dist;
                }
            }
        }
    }
}

void Data::calculateFeasibility(std::chrono::steady_clock::time_point deadline) {
    checkReadDeadline(deadline);

    this->feasibility_matrix = std::vector<std::vector<bool>>(nodes.size(), std::vector<bool>(nodes.size(), true));
    for (int i = 0; i < nb_customers + 1; ++i) {
        checkReadDeadline(deadline);
        for (int j = 0; j < nb_customers + 1; ++j) {
            if (i != j) {
                if (nodes[i].open_time + nodes[i].service_time + time_distances[i][j] > nodes[j].close_time) {
                    this->feasibility_matrix[i][j] = false;
                }
                if (!capacityFeasible(nodes[i].delivery + nodes[j].delivery, capacity) ||
                    !capacityFeasible(nodes[i].pickup + nodes[j].delivery, capacity) ||
                    !capacityFeasible(nodes[i].pickup + nodes[j].pickup, capacity)) {
                    this->feasibility_matrix[i][j] = false;
                }
            }
        }
    }
}
