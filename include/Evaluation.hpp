#ifndef EFR_ILS_EVALUATION_HPP
#define EFR_ILS_EVALUATION_HPP

#include <iostream>
#include "Config.hpp"
#include "Route.hpp"

class EvalElem {
public:
    double cost = 0, duration_time = 0, open_time = 0, close_time = 0, wait_time = 0, reverse_time = 0,
        in_load = 0, out_load = 0, max_load = 0;
    EvalElem() = default;
    ~EvalElem() = default;
    explicit EvalElem(Node *node);
    EvalElem(Route *route, int start_idx, int end_idx);

    static EvalElem reversed(Route *route, int start_idx, int end_idx, bool monotone_load);
    EvalElem add(EvalElem &ee, double dist, double time_dist) const;
};

class EvalResult {
public:
    Route *ri = nullptr, *rj = nullptr;
    Node *pi = nullptr, *pj = nullptr;
    SuperNode spi, spj;
    double score = INF;
    bool accepted = false;
    bool empty = true;
    int evaluated = 0;   

};

#endif 
