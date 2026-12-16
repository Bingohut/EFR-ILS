#include "Node.hpp"

DataNode::DataNode(int id, double x, double y, double delivery, double pickup, double open_time, double close_time, double service_time) {
    this->id = id;
    this->x = x;
    this->y = y;
    this->delivery = delivery;
    this->pickup = pickup;
    this->open_time = open_time;
    this->close_time = close_time;
    this->service_time = service_time;
}

Node::Node(const DataNode &node) : DataNode(node) {}
