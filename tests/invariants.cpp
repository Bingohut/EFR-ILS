#include "EjectionPool.hpp"
#include "EFRILS.hpp"
#include "Searcher.hpp"
#include "SolutionValidation.hpp"
#include "Operator.hpp"
#include "RemovalStructureTemplates.hpp"
#include <iostream>
#include <limits>

static void require(bool condition, const char *message) {
    if (!condition) throw std::runtime_error(message);
}

static Route *route(Data &data, std::initializer_list<int> ids) {
    std::unique_ptr<Route> result(new Route(data.depot));
    Node *last = result->head;
    for (int id : ids) {
        Node *node = new Node(data.nodes[id]);
        result->insert(last, node);
        last = node;
    }
    result->update();
    return result.release();
}

static void checkWalkScores() {
    Parameters params;
    Random rng(1);
    Data data(&params);
    data.nb_customers = 2;
    data.capacity = 10;
    data.dist_time_ratio = 100;
    data.std_dist_delta = 1;
    data.nodes = {DataNode(0,0,0,0,0,0,100,0),
                  DataNode(1,0,0,0,0,0,10,0),
                  DataNode(2,0,0,0,0,0,10,0)};
    data.depot = data.nodes.front();
    data.distances.resize(3);
    data.time_distances.resize(3);
    data.feasibility_matrix.assign(3, std::vector<bool>(3,true));
    data.distances[0][1] = data.distances[1][2] = data.distances[2][0] = 5;
    data.distances[0][2] = data.distances[2][1] = data.distances[1][0] = 4;
    data.time_distances[0][1] = data.time_distances[1][2] = data.time_distances[2][0] = 1;
    data.time_distances[0][2] = 5;
    data.time_distances[2][1] = 9;
    data.time_distances[1][0] = 1;
    Solution::setContext(&rng, &params, &data);
    Route::setContext(&data);
    Operator::setContext(&rng, &params, &data);
    Solution work;
    work.routes.push_back(route(data, {1, 2}));
    work.update();

    Operator op;
    op.init(true);
    const auto strict = op.operate(&work, RELOCATE_1);
    require(!strict.empty && !strict.accepted, "strict walk accepted an uphill move");
    op.setAcceptThreshold(1000);
    require(op.operate(&work, RELOCATE_1).accepted,
            "cached scan hid a move after the LAHC threshold relaxed");

    data.depot.open_time = 10;
    data.depot.service_time = 1;
    data.nodes[0] = data.depot;
    std::unique_ptr<Route> late(route(data, {1}));
    const auto evaluated = EvalElem(late.get(), 0, late->size);
    require(late->nodes[1]->arrive_time == 12 && !late->tw_feasible
                && late->reverse_time == evaluated.reverse_time,
            "route scan and segment evaluation disagree on depot departure");
}

static void checkAsymmetricSwapCache() {
    Parameters params;
    Random rng(1);
    Data data(&params);
    data.nb_customers = 4;
    data.capacity = 4;
    data.symmetric = false;
    data.distances.resize(5);
    data.time_distances.resize(5);
    data.feasibility_matrix.assign(5, std::vector<bool>(5, false));
    for (int id = 0; id <= 4; ++id)
        data.nodes.emplace_back(id, 0, 0, id != 0, 0, 0, 100, 0);
    data.depot = data.nodes.front();

    const auto set_arc = [&](int from, int to, double distance) {
        data.feasibility_matrix[from][to] = true;
        data.distances[from][to] = distance;
        data.time_distances[from][to] = 1;
    };
    for (int from = 0; from <= 4; ++from)
        set_arc(from, (from + 1) % 5, 10);
    // Only the (2,1) ordering is eligible, yielding 0-4-3-1-2-0.
    set_arc(0, 4, 1);
    set_arc(4, 3, 1);
    set_arc(3, 1, 1);
    set_arc(2, 0, 1);

    Solution::setContext(&rng, &params, &data);
    Route::setContext(&data);
    Operator::setContext(&rng, &params, &data);
    Solution work;
    work.routes.push_back(route(data, {1, 2, 3, 4}));
    work.update();

    Operator op;
    op.init(true);
    op.setAcceptThreshold(-1000);
    const auto strict = op.operate(&work, SWAP_1_2);
    require(!strict.accepted,
            "expected no accepted move under the strict threshold");
    op.setAcceptThreshold(-PRECISION);
    require(op.operate(&work, SWAP_1_2).accepted && work.cost == 14
                && SolutionValidation::completeFeasible(work, data),
            "cached (1,2) scan hid an improving (2,1) move");
}

static void checkDecimalFleetBound(const char *instance_file) {
    Parameters params;
    params.dataset = "JD";
    params.instance_file = instance_file;
    Random rng(1);
    Data data(&params);
    data.read();
    Solution::setContext(&rng, &params, &data);
    Route::setContext(&data);
    Solution work;
    work.routes.push_back(route(data, {1, 2}));
    work.routes.push_back(route(data, {3, 4}));
    work.update();
    require(SolutionValidation::completeFeasible(work, data),
            "both routes must fit with the per-route capacity tolerance");
    require(data.pickup_sum > 2 * data.capacity + PRECISION && data.min_vehicles == work.nb_vehicle,
            "fleet lower bound must allow a capacity tolerance for each route");
}

static void checkInterRouteRelocate() {
    Parameters params;
    params.dispatch_cost = 0;
    Random rng(1);
    Data data(&params);
    data.nb_customers = 4;
    data.capacity = 10;
    data.feasibility_matrix.assign(5, std::vector<bool>(5, true));
    data.distances.resize(5);
    data.time_distances.resize(5);
    const double distances[5][5] = {
        {0, 2, 1, 3, 4}, {2, 0, 12, 14, 11}, {1, 12, 0, 17, 6},
        {3, 14, 17, 0, 5}, {4, 11, 6, 5, 0},
    };
    for (int i = 0; i < 5; ++i) {
        data.nodes.emplace_back(i, 0, 0, i == 0 ? 0 : 1, 0, 0, 100, 0);
        for (int j = 0; j < 5; ++j) {
            data.distances[i][j] = distances[i][j];
            data.time_distances[i][j] = i == j ? 0 : 1;
        }
    }
    data.depot = data.nodes.front();
    Solution::setContext(&rng, &params, &data);
    Route::setContext(&data);
    Operator::setContext(&rng, &params, &data);

    Solution work;
    work.routes.push_back(route(data, {1, 2}));
    work.routes.push_back(route(data, {3, 4}));
    work.update();
    const double before = work.cost;

    Operator op;
    op.init(true);
    const auto result = op.operate(&work, RELOCATE_1);
    require(result.accepted && result.score == -8 && work.cost == before - 8,
            "expected an improving relocation between routes");
    require(SolutionValidation::completeFeasible(work, data),
            "inter-route relocation must preserve complete feasibility");
}

static void checkConstructionTimeWindows() {
    Parameters params;
    Random rng(1);
    Data data(&params);
    data.nb_customers = 2;
    data.capacity = 2;
    data.delivery_sum = 2;
    data.std_dist_delta = 3;
    data.symmetric = false;
    data.nodes = {DataNode(0, 0, 0, 0, 0, 0, 100, 0),
                  DataNode(1, 0, 0, 1, 0, 2.0000005, 10, 0),
                  DataNode(2, 0, 0, 1, 0, 0, 3, 0)};
    data.depot = data.nodes.front();
    data.distances.resize(3);
    data.time_distances.resize(3);
    data.distances[0][1] = data.distances[1][2] = data.distances[2][0] = 1;
    data.distances[0][2] = data.distances[2][1] = data.distances[1][0] = 2;
    data.time_distances[0][2] = data.time_distances[2][0] = 2;
    data.time_distances[0][1] = data.time_distances[1][0] = 1;
    data.time_distances[1][2] = data.time_distances[2][1] = 1;
    Solution::setContext(&rng, &params, &data);
    Route::setContext(&data);

    Solution work;
    require(work.RCRS(std::chrono::steady_clock::time_point::max()),
            "construction did not complete the tight-window instance");
    require(SolutionValidation::completeFeasible(work, data) && work.nb_vehicle == 1
                && work.routes[0]->head->next->id == 2,
            "construction chose the cheaper landing with a positive time-window violation");
    const Route &asymmetric = *work.routes[0];
    require(asymmetric.rev_open_time_matrix.empty() && asymmetric.rev_close_time_matrix.empty()
                && asymmetric.rev_duration_time_matrix.empty() && asymmetric.rev_wait_time_matrix.empty()
                && asymmetric.rev_reverse_time_matrix.empty() && asymmetric.rev_out_load_matrix.empty()
                && asymmetric.rev_max_load_matrix.empty(),
            "asymmetric routes allocated reverse segment matrices");

    // Model preprocessing that already used up the initialization share.
    // A complete first seed must still be built. Improvement consumes extra RNG draws.
    data.feasibility_matrix.assign(3, std::vector<bool>(3, true));
    const int next_after_construction = rng.randomInt(1000000);
    rng = Random(1);
    params.init_solutions = 1;
    params.init_budget_share = 0.1;
    params.max_running_time = 4.0;
    const auto run_start = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    const auto deadline = run_start + std::chrono::seconds(4);
    Searcher::setDeadline(deadline);
    EFRILS solver(&rng, &params, &data, run_start);
    solver.initialize();
    require(SolutionValidation::completeFeasible(solver.best(), data)
                && solver.best().sameRouting(work),
            "expired initialization share blocked the first feasible seed");
    require(rng.randomInt(1000000) == next_after_construction,
            "first-seed improvement ran after the initialization share expired");
    require(Searcher::deadline() == deadline,
            "initialization did not leave the global deadline for the next phase");
    Searcher::setDeadline(std::chrono::steady_clock::time_point::max());
}

int main(int argc, char **argv) {
    try {
        checkWalkScores();
        checkAsymmetricSwapCache();
        if (argc > 1) checkDecimalFleetBound(argv[1]);
        checkInterRouteRelocate();
        checkConstructionTimeWindows();
        // Structure allocation: fraction templates respect per-route caps, never
        // overdraw, take at least one customer from every selected route, and
        // refuse route counts beyond the candidate list.
        {
            const std::vector<std::pair<int,int>> cap_len={{6,8},{4,5},{4,5},{2,3}};
            for(int arm=0;arm<RemovalStructureTemplates::template_count;++arm) {
                const auto slots=RemovalStructureTemplates::allocation(3,arm,cap_len);
                require(static_cast<int>(slots.size())==3,"allocation must cover the selected routes");
                for(size_t i=0;i<slots.size();++i) {
                    require(slots[i]>=1,"allocation emitted an empty slot");
                    require(slots[i]<=cap_len[i].first,"allocation overdraws a route cap");
                }
            }
            require(RemovalStructureTemplates::allocation(5,1,cap_len).empty(),
                    "route counts beyond the candidate list must be rejected");
            require(RemovalStructureTemplates::allocation(1,1,cap_len).size()==1,
                    "single-route allocation still produces a patch");
            const std::vector<std::pair<int,int>> no_caps={{0,0},{0,0}};
            for(int arm=0;arm<RemovalStructureTemplates::template_count;++arm)
                require(RemovalStructureTemplates::allocation(1,arm,no_caps).empty(),
                        "zero-capacity routes must yield an empty allocation");
        }
        // Structure menu mask: mask 63 reproduces the unmasked action set,
        // a single enabled template collapses the menu to its class, an
        // enabled alias carries its class on its own index, and masking
        // only unavailable templates empties the menu.
        {
            const std::vector<std::pair<int,int>> caps={{2,8},{2,8}}; // capped: 0/1/2/4/5 share one take, 3 differs
            const auto full=RemovalStructureTemplates::actions(caps);
            const auto all=full.masked(63u);
            require(all.take == full.take && all.classes == full.classes,
                    "mask 63 must reproduce the unmasked actions");
            const auto single=full.masked(1u<<2);
            require(single.classes==std::vector<int>{2} && single.take[2]==full.take[2],
                    "masking a single template must leave exactly its class");
            for (int a=0;a<RemovalStructureTemplates::template_count;++a)
                if (a!=2)
                    require(single.take[a].empty(),
                            "masked-out templates must be cleared");
            const auto alias=full.masked(1u<<1); // arm 1 aliases arm 0 here
            require(alias.classes==std::vector<int>{1} && alias.take[1]==full.take[0],
                    "an enabled alias must carry its class on its own index");
            const auto one=RemovalStructureTemplates::actions({{6,8}});
            const auto masked34=one.masked((1u<<3)|(1u<<4)); // unavailable on single-route episodes
            require(masked34.classes.empty() && masked34.take[3].empty(),
                    "masking only unavailable templates must empty the menu");
        }
        Parameters params;
        Random rng(1);
        {
            Data boundary(&params);
            boundary.nb_customers = 3;
            boundary.capacity = 2.5;
            boundary.nodes = {DataNode(0,0,0,0,0,0,100,0),
                              DataNode(1,0,0,0.0024,0,0,100,0),
                              DataNode(2,0,0,2.4761,0.0471,0,100,0),
                              DataNode(3,0,0,0.0215,0,0,100,0)};
            boundary.depot = boundary.nodes.front();
            boundary.distances.resize(4);
            boundary.time_distances.resize(4);
            Route::setContext(&boundary);
            std::unique_ptr<Route> full(route(boundary,{1,2,3}));
            require(full->head->cap_feasible && full->cap_feasible && full->overload == 0.0,
                    "rounding at the JD capacity boundary rejected a full route");
            boundary.nodes[3].delivery += 1e-4;
            std::unique_ptr<Route> over(route(boundary,{1,2,3}));
            require(!over->head->cap_feasible && !over->cap_feasible && over->overload > PRECISION,
                    "capacity tolerance accepted a genuine departure overload");
        }
        Data data(&params);
        data.nb_customers = 2;
        data.min_vehicles = 1;
        data.capacity = 10;
        data.delivery_sum = 9;
        data.pickup_sum = 5;
        data.dist_time_ratio = 1;
        data.std_dist_delta = 4;
        data.monotone_load = false;
        data.nodes = {DataNode(0,0,0,0,0,0,100,0),
                      DataNode(1,1,0,1,5,0,100,0),
                      DataNode(2,2,0,8,0,0,100,0)};
        data.depot = data.nodes.front();
        data.distances.resize(3);
        data.time_distances.resize(3);
        data.feasibility_matrix.assign(3,std::vector<bool>(3,true));
        for (int i=0; i<3; ++i) for (int j=0; j<3; ++j) {
            data.distances[i][j] = std::abs(i-j);
            data.time_distances[i][j] = std::abs(i-j);
        }
        Solution::setContext(&rng,&params,&data);
        Route::setContext(&data);
        Searcher::setContext(&rng,&params,&data);
        EjectionPool::setContext(&rng,&params,&data);

        // Feasible reinsertion must respect nonmonotone load for every arm.
        // A bounded failure must restore the partial routes and detached pool.
        for (int arm=0;arm<7;++arm) {
            Solution partial;
            partial.routes.push_back(route(data,{}));
            std::vector<Node*> missing{new Node(data.nodes[1]),new Node(data.nodes[2])};
            FeasibleInsertionStats stats;
            Insertion insertion;
            const bool done=insertion.reinsertFeasible(partial.routes,missing,
                static_cast<InsertMode>(arm),std::chrono::steady_clock::now()+std::chrono::seconds(2),stats);
            partial.update();
            require(done && missing.empty() && SolutionValidation::completeFeasible(partial,data),
                    "feasible escape insertion lost coverage or accepted nonmonotone overload");
        }
        {
            Solution partial;
            partial.routes.push_back(route(data,{}));
            std::vector<Node*> missing{new Node(data.nodes[1]),new Node(data.nodes[2])};
            FeasibleInsertionStats stats;
            Insertion insertion;
            const bool done=insertion.reinsertFeasible(partial.routes,missing,InsertMode::Best,
                std::chrono::steady_clock::now()-std::chrono::seconds(1),stats);
            require(!done && missing.size()==2 && partial.routes[0]->size==1 &&
                    partial.routes[0]->head->next==partial.routes[0]->head &&
                    stats.outcome==FeasibleInsertionStats::Deadline,
                    "bounded failed repair did not undo placements and preserve pool ownership");
            for (Node *node:missing) delete node;
        }

        Solution overloaded;
        overloaded.routes.push_back(route(data,{1,2}));
        overloaded.update();
        require(!overloaded.feasible && overloaded.routes[0]->max_load == 13,
                "nonmonotone load overflow was not detected");
        require(!SolutionValidation::completeFeasible(overloaded,data),"overload accepted");
        Solution feasible;
        feasible.routes.push_back(route(data,{2,1}));
        feasible.update();
        require(SolutionValidation::completeFeasible(feasible,data),"feasible route rejected");
        const auto reversed = EvalElem::reversed(feasible.routes[0], 1, 2, data.monotone_load);
        require(reversed.max_load == 13, "symmetric route lost its reverse nonmonotone load summary");
        Solution copy(feasible);
        require(copy.routes[0] != feasible.routes[0] &&
                copy.routes[0]->head->next != feasible.routes[0]->head->next,
                "solution copy aliases route storage");
        require(feasible.sameRouting(copy) && !feasible.sameRouting(overloaded),
                "routing equality must preserve the customer order within each route");
        copy.routes[0]->head->next->id = 1;
        require(!SolutionValidation::completeFeasible(copy,data),"duplicate customer accepted");
        require(SolutionValidation::completeFeasible(feasible,data),"copy corrupted source");

        Solution fewer, shorter;
        fewer.feasible = shorter.feasible = true;
        fewer.nb_vehicle = 1; fewer.cost = 5000; fewer.total_cost = 7000;
        shorter.nb_vehicle = 2; shorter.cost = 1; shorter.total_cost = 4001;
        require(shorter.betterThan(&fewer) && !fewer.betterThan(&shorter),
                "The lower total cost must win across fleet sizes");

        Solution seed;
        seed.routes.push_back(route(data,{1}));
        seed.routes.push_back(route(data,{2}));
        seed.update();
        Solution reordered(seed);
        std::swap(reordered.routes[0], reordered.routes[1]);
        require(seed.sameRouting(reordered) && !seed.sameRouting(feasible),
                "routing equality must ignore route order and distinguish fleet sizes");
        Searcher searcher;
        // Equal prefilled history and current state leave no uphill slack,
        // regardless of the dispatch charge included in the objective.
        for (double dispatch : {0.0, 2000.0, 100000.0}) {
            data.setDispatchCost(dispatch);
            feasible.update();
            auto drawAfterWalk = [&](bool prefill) {
                Random walk_rng(1);
                Searcher::setContext(&walk_rng, &params, &data);
                Searcher::setDeadline(std::chrono::steady_clock::now() + std::chrono::seconds(2));
                std::unique_ptr<Solution> walked(searcher.neighborhoodWalk(
                    new Solution(feasible), nullptr, 4, prefill));
                require(SolutionValidation::completeFeasible(*walked, data),
                        "LAHC returned an invalid solution");
                return walk_rng.randomInt(1000000);
            };
            const int after_strict_start = drawAfterWalk(false);
            require(drawAfterWalk(true) == after_strict_start,
                    "Equal LAHC states allowed an extra uphill move");
        }
        Searcher::setContext(&rng, &params, &data);
        data.setDispatchCost(params.dispatch_cost);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        Searcher::setDeadline(deadline);
        EjectionPool pool;
        const auto expired = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
        require(pool.searchWithFailureRecovery(&seed, &searcher, expired) == nullptr && Searcher::deadline() == deadline,
                "expired campaign changed the search deadline or returned a candidate");
        Solution unfinished;
        require(!unfinished.RCRS(expired), "construction continued past an expired deadline");
        std::unique_ptr<Solution> reduced(pool.searchWithFailureRecovery(&seed, &searcher, deadline));
        require(reduced && reduced->nb_vehicle == 1 &&
                SolutionValidation::completeFeasible(*reduced,data),
                "EP did not return an independently coverage-checked reduction");
        require(seed.nb_vehicle == 2 && SolutionValidation::completeFeasible(seed,data),
                "EP modified its input seed");
        std::cout << "PASS: nonmonotone load, exact coverage, deep copy, objective order, EP reduction and seed immutability\n";
    } catch (const std::exception &e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
