#ifndef EFR_ILS_OPERATOR_HPP
#define EFR_ILS_OPERATOR_HPP

#include <unordered_map>
#include <utility>
#include "Solution.hpp"
#include "Evaluation.hpp"

enum Neighborhood {
    RELOCATE_1, SWAP_1_1, SWAP_1_2,
    SWAP_2_2, SWAP_2_3, SWAP_3_3,
    TWO_OPT_STAR, TWO_OPT_INTRA,
};

class Operator {
private:
    static Random *random;
    static Parameters *params;
    static Data *data;
    double w0 = 1, w1 = 1, w2 = 1;
    double cost_coef = 1, time_coef = 1, load_coef = 1;
    double adjust_factor = 0.5;
    double min_pr = 0.1;
    double max_pr = 1e4;
    EvalResult relocate(Solution *solution, int len);
    EvalResult swap(Solution *solution, int len_i, int len_j);
    EvalResult twoOptStar(Solution *solution);
    EvalResult twoOptIntra(Solution *solution);
    void _intraRelocate(Route *route, int len, EvalResult &res);
    void _intraSwap(Route *route, int len_i, int len_j, EvalResult &res);
    void _intraTwoOpt(Route *route, EvalResult &res);
    void _interRelocate(Route *ri, Route *rj, int len, EvalResult &res);
    void _interSwap(Route *ri, Route *rj, int len_i, int len_j, EvalResult &res);
    void _twoOptStar(Route *ri, Route *rj, EvalResult &res);
    double getScore(double cost_delta, double time_delta, double load_delta) const;
    static bool betterMove(EvalResult &res, double score);

    static bool skip(int id1, int id2);

    struct PairScan {
        int stamp;
        bool evaluated;
        double threshold;
    };
    std::unordered_map<uint64_t, PairScan> pair_cache_;
    std::vector<int> route_stamp_;
    int num_updates_ = 1;

    double accept_threshold_ = -PRECISION;

    bool lahc_walk_ = false;

    bool repair_walk_ = false;
    uint64_t pairKey(int op, int i, int j) const;
    bool pairUnchanged(int op, int i, int j, int r_size);
    void pairScanned(int op, int i, int j, bool evaluated, int r_size);
    void moveApplied(Solution *solution, Route *a, Route *b);

    void recordPairScan(int op, int i, int j, int ev0,
                        EvalResult &res, int r_size);

public:
    Operator() = default;
    static void setContext(Random *_random, Parameters *_params, Data *_data);
    void init(bool flag);
    void update(Solution *solution);
    void setAcceptThreshold(double threshold) { accept_threshold_ = threshold; }
    void setLahcWalk(bool walk) { lahc_walk_ = walk; }
    double timeCoef() const { return time_coef; }
    double loadCoef() const { return load_coef; }
    EvalResult operate(Solution *solution, int opt_type);
};

#endif
