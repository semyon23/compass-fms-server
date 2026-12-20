#include "missions/BranchGuard.hpp"

#include <catch2/catch_test_macros.hpp>
#include <stdexcept>

using namespace traffic;

TEST_CASE("A pocket exit keeps its turn at the fork", "[branch-maneuver][branch-choice]") {
    // P и K — карманы у X. Дальше можно ехать через B или D.
    Graph g;
    g.map_id = "fork";
    g.version = 2;
    g.nodes = {{"P",0,0}, {"X",1,0}, {"B",2,1}, {"D",2,-1}, {"U",3,1},
               {"V",3,-1}, {"G",4,0}, {"W",3,3}, {"Z",3,-3}, {"K",1,2}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"PX",0,1,1}, {"XB",1,2,1}, {"BU",2,4,1}, {"UG",4,6,1},
               {"XD",1,3,1}, {"DV",3,5,1}, {"VG",5,6,1}, {"UW",4,7,14},
               {"VZ",5,8,2}, {"XP",1,0,1}, {"XK",1,9,2}, {"KX",9,1,2}};
    ProtectedRoute path{"A","a","fork",2,{0,1,2,4,6},{0,1,2,3}};
    std::vector<ProtectedRoute> held{{"A","a","fork",2,{0},{}},
        {"B","b","fork",2,{4,7},{7}}, {"C","c","fork",2,{5,8},{8}}};
    const std::vector<TrafficOccupant> fleet{{"A","fork","P",true,true},
        {"B","fork","U",false,true}, {"C","fork","V",false,true}};

    const auto decide = [&] {
        routing::Router router(g, 1);
        TimedDetourPlanner planner(g, 1);
        DetourTiming timing{planner, [](const auto&) -> DetourObservation {
            return {.moving_order = DetourOrder{2, 1}, .confirmed_exit_edges = 1};
        }, {}};
        const auto yes = [](auto) { return true; };
        timing.branch.emplace(0, yes);
        timing.ready_opposing = [](auto) { return false; };
        return FixedRouteGate{}.plan_extension(g, fleet, held, path, yes, &router, &timing,
            false, &planner.grant_window, held.front().edges.empty());
    };

    // Старт в P без предыдущего въезда. Более быстрый путь через D доступен.
    const auto start = decide();
    REQUIRE(start.detour);
    CHECK(start.branch_change);
    REQUIRE(start.detour->nodes.at(2) == 3);

    SECTION("State confirms X to P, keep the return from P through X") {
        path.nodes = {1,0,1,2,4,6};
        path.edges = {9,0,1,2,3};
        path.reached = 1;
        held.front() = {"A","a","fork",2,{1,0},{9},1};
        SECTION("the other branch opens earlier") { g.edges[8].length = 1; }
        SECTION("both roads are slow") { g.edges[8].length = 14; }
    }
    SECTION("the approach itself must be traversed in both directions") {
        g.edges.push_back({"PU",0,4,3});
        path.nodes = {0,1,0,4,6};
        path.edges = {0,9,12,3};
    }
    SECTION("the current step still needs the pocket K") {
        path.nodes = {0,1,9,1,2,4,6};
        path.edges = {0,10,11,1,2,3};
    }
    SECTION("a previous edge outside this fork does not freeze the route") {
        g.edges.push_back({"KP",9,0,2});
        path.nodes = {9,0,1,2,4,6};
        path.edges = {12,0,1,2,3};
        path.reached = 1;
        held.front() = {"A","a","fork",2,{9,0},{12},1};
        const auto next = decide();
        REQUIRE(next.detour);
        CHECK(next.branch_change);
        CHECK(next.detour->nodes.at(2) == 3);
        return;
    }
    SECTION("the issued turn cannot be replaced") {
        held.front() = {"A","a","fork",2,{0,1,2},{0,1}};
        CHECK_FALSE(decide().detour);
        path.nodes = start.detour->nodes;
        path.edges = start.detour->edges;
        CHECK_THROWS_AS(decide(), std::invalid_argument);
        return;
    }

    const auto grant = decide();
    REQUIRE(grant.granted);
    CHECK_FALSE(grant.branch_change);
    CHECK_FALSE(grant.detour);
    CHECK_FALSE(grant.review_at_fork);
    CHECK(grant.released_nodes > held.front().nodes.size());
}

TEST_CASE("Only an independent move may change its branch", "[branch-maneuver]") {
    std::map<std::string, GroupTurn> turns;
    std::map<std::string, DepartureOrder> orders;
    const BranchGuard guard{turns, orders, 7};
    Mission job{.id="a", .map_id="fork", .robot_id="A", .steps={{"G"}}};
    const ProtectedRoute path{"A","a/0/s0","fork",2,{0,1,2},{0,1}};
    std::optional<ServiceTurn> exit;
    const auto allowed = [&] { return guard.allows(job, 0, path, exit); };
    REQUIRE(allowed());

    SECTION("ordinary yield") { job.yield_from = "P"; }
    SECTION("transit yield") { job.transit_yield.emplace(); }
    SECTION("action on this step") { job.steps[0].actions.push_back({{"actionType","pick"}}); }
    SECTION("the work point exit belongs to this step") {
        exit = ServiceTurn{"a/0/s1", 0};
        CHECK(allowed());
        exit->key = path.key;
    }
    SECTION("the group is recorded under another mission") {
        auto& turn = turns["b"];
        turn.route = {"B","b/0/s0","fork",2,{4,7},{7}};
        turn.epoch = 7;
        turn.key = path.key;
        CHECK_FALSE(allowed());  // A ведёт группу.
        turn.key = "c/0/s0";
        CHECK(allowed());        // Группа B и C не мешает A.
        turn.participants.push_back(path.key);
        CHECK_FALSE(allowed());  // A участвует во встречном проезде.
        turn.active = false;
        CHECK(allowed());
        turn.active = true;
    }
    SECTION("the leader receives a grant after the branch calculation") {
        // Запись появляется между выбором ветки и постановкой команды.
        auto& order = orders["B"];
        order.map = "fork";
        order.version = 2;
        order.epoch = 7;
        order.sequence = {{"B","b/0/s0",0,{7}}, {"A","a/0/s1",0,{0,1}}, {"C","c/0/s0",0,{8}}};
        CHECK(allowed());       // Согласован только будущий шаг A.
        order.sequence[1].key = path.key;
        CHECK(guard.in_group(path));
        order.epoch = 6;
        CHECK(allowed());       // Запись прошлого подключения устарела.
        order.epoch = 7;
    }
    CHECK_FALSE(allowed());
}
