#include <catch2/catch_test_macros.hpp>

#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GrantWindow.hpp"
#include "traffic/ParkingExit.hpp"

namespace {

constexpr std::uint32_t n003 = 0, n002 = 1, n001 = 2, n004 = 3, n033 = 4;
constexpr std::uint32_t side_start = 5, side_goal = 6;

Graph yard() {
    Graph graph;
    graph.nodes.resize(7);
    const auto road = [&](std::uint32_t from, std::uint32_t to) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, 1.0});
    };
    // У n003 два пути к n033. Стоянки n001 и n004 закрывают их по одному.
    road(n003, n002);
    road(n002, n001);
    road(n001, n033);
    road(n003, n004);
    road(n004, n033);
    road(side_start, side_goal);
    return graph;
}

} // namespace

TEST_CASE("Parking is delayed only when it removes the last available exit", "[parking-exit]") {
    const auto graph = yard();
    routing::Router router(graph, 1.0);
    const std::array steps{traffic::ParkingContinuation{n003, n033}};
    const std::array parked_at_n004{n004};

    // Первый шаг уже заканчивается в n003. Вторая стоянка перекроет продолжение.
    const auto blocked = traffic::parking_blocks_exit(router, n001, parked_at_n004, steps);
    REQUIRE(blocked);
    CHECK(*blocked == 0);

    // После подтверждённого освобождения n004 путь через него доступен.
    CHECK_FALSE(traffic::parking_blocks_exit(router, n001, {}, steps));
    CHECK_FALSE(traffic::parking_blocks_exit(router, side_goal, parked_at_n004, steps));
    CHECK_FALSE(traffic::parking_blocks_exit(router, n004, parked_at_n004, steps));

    const std::array both_parked{n001, n004};
    CHECK_FALSE(traffic::parking_blocks_exit(router, side_goal, both_parked, steps));
}

TEST_CASE("Parking exit checks use the direction and availability of each road", "[parking-exit]") {
    auto graph = yard();
    auto& alternate = graph.edges[3]; // n003 → n004
    REQUIRE(alternate.from == n003);
    REQUIRE(alternate.to == n004);

    SECTION("only the opposite direction is open") {
        std::swap(alternate.from, alternate.to);
    }
    SECTION("the alternate road is closed") {
        alternate.max_speed = 0.0;
    }

    routing::Router router(graph, 1.0);
    const std::array steps{traffic::ParkingContinuation{n003, n033}};
    CHECK(traffic::parking_blocks_exit(router, n001, {}, steps).has_value());
}

TEST_CASE("Parking exit identifies the affected continuation among other missions", "[parking-exit]") {
    routing::Router router(yard(), 1.0);
    const std::array parked{n004};
    const std::array steps{
        traffic::ParkingContinuation{side_start, side_goal}, // Независимое движение.
        traffic::ParkingContinuation{n033, n033},            // Робот уже на цели.
        traffic::ParkingContinuation{n003, n033}};
    const auto blocked = traffic::parking_blocks_exit(router, n001, parked, steps);
    REQUIRE(blocked);
    CHECK(*blocked == 2);

    // Стоянка может закрыть не только ребро пути, но и сам его старт или цель.
    CHECK(traffic::parking_blocks_exit(router, n003, parked, steps) == std::size_t{2});
    CHECK(traffic::parking_blocks_exit(router, side_goal, parked, steps) == std::size_t{0});
}

TEST_CASE("A new continuation can be checked against already reserved parking", "[parking-exit]") {
    routing::Router router(yard(), 1.0);
    const traffic::ParkingContinuation step{n003, n033};
    const std::array parked_at_n004{n004};
    const std::array parked_and_reserved{n004, n001};
    CHECK(traffic::parking_exit_available(router, step, parked_at_n004));
    CHECK_FALSE(traffic::parking_exit_available(router, step, parked_and_reserved));
}

TEST_CASE("A service pocket has the same single entrance and exit", "[shared-service-stop]") {
    Graph graph;
    graph.nodes.resize(3);
    graph.edges = {{"in", 1, 0, 1.0}, {"out", 0, 1, 1.0}, {"parallel-in", 1, 0, 1.0}};
    bool is_pocket = true;

    SECTION("parallel edges still have one neighbour") {}
    SECTION("a second entrance makes it a through node") {
        graph.edges.push_back({"other-in", 2, 0, 1.0});
        is_pocket = false;
    }
    SECTION("a second exit makes it a through node") {
        graph.edges.push_back({"other-out", 0, 2, 1.0});
        is_pocket = false;
    }
    SECTION("a one-way entrance cannot be used to leave") {
        graph.edges.erase(graph.edges.begin() + 1);
        is_pocket = false;
    }

    const traffic::GrantWindow window(graph, 1.0);
    if (is_pocket) {
        CHECK(window.single_access(0) == std::uint32_t{1});
    } else {
        CHECK_FALSE(window.single_access(0));
    }
}

TEST_CASE("A shared service visit requires its planned departure to clear the access",
          "[shared-service-stop]") {
    Graph graph;
    for (const auto* id : {"P", "J", "X", "Y"}) {
        graph.node_index.emplace(id, static_cast<std::uint32_t>(graph.nodes.size()));
        graph.nodes.push_back({id});
    }
    const std::array<std::string, 4> exit{"P", "J", "X", "Y"};
    const std::array blocked_access{std::uint32_t{1}};
    const std::array blocked_departure{std::uint32_t{2}};

    // P–J освобождает карман, а ожидание на J ещё перекрывает въезд.
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, std::span(exit).first(2), {}));
    CHECK(traffic::service_departure_clear(graph, 0, 1, exit, {}));
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, exit, blocked_access));
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, exit, blocked_departure));

    const std::array<std::string, 4> reentry{"P", "J", "X", "J"};
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, reentry, {}));
}

TEST_CASE("A shared visit can use a free departure around a blocked route", "[service-departure]") {
    using namespace traffic;
    enum Node : std::uint32_t { Pocket, Junction, Approach, Busy, Goal, Side, Body };
    enum Edge : std::uint32_t { Arrive, Enter, Leave, Direct, ToGoal, Back, Bypass, ToApproach };
    Graph graph{.map_id = "test", .version = 1};
    graph.nodes = {{"P", 0, -5}, {"J", 0, 0}, {"A", -6, 0}, {"X", 6, 0},
                   {"G", 0, 9}, {"S", -6, 4}, {"B", -3, 0.05}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"AJ", Approach, Junction, 6}, {"JP", Junction, Pocket, 5},
                   {"PJ", Pocket, Junction, 5}, {"JX", Junction, Busy, 6},
                   {"XG", Busy, Goal, 11}, {"JA", Junction, Approach, 6},
                   {"AG", Approach, Goal, 11}, {"SA", Side, Approach, 4}};
    std::vector<TrafficOccupant> fleet{{"visit", "test", "A", true, true, 0.3},
                                      {"park", "test", "X", true, false, 0.3}};
    std::map<std::string, ProtectedRoute> held{
        {"visit", {"visit", "visit/0/s0", "test", 1, {Approach, Junction, Pocket}, {Arrive, Enter}, 0}}
    };
    ProtectedRoute planned{"visit", "visit/0/s1", "test", 1,
                           {Pocket, Junction, Busy, Goal}, {Leave, Direct, ToGoal}, 0};
    std::optional<std::uint32_t> access = Junction;
    bool allow_detour = true;
    std::vector<std::uint32_t> expected{Pocket, Junction, Approach, Goal};

    SECTION("arrival releases the visitor's old approach") {
        // X занят. Когда visitor доедет до P, через A можно вернуться на свободную ветку.
    }
    SECTION("use the planned route when it is open") {
        fleet[1].node = "S";
        expected = planned.nodes;
    }
    SECTION("a through point can use another exit") {
        graph.edges.push_back({"PA", Pocket, Approach, 8});
        access.reset();
        expected = {Pocket, Approach, Goal};
    }
    SECTION("a reserved approach remains protected") {
        fleet[0].node = "J";
        held.at("visit").reached = 1;
        fleet.push_back({"peer", "test", "S", false, true, 0.3});
        held.emplace("peer", ProtectedRoute{"peer", "peer/0/s0", "test", 1,
                                            {Side, Approach}, {ToApproach}, 0});
        expected.clear();
    }
    SECTION("a body beside the bypass can close it") {
        fleet.push_back({"near", "test", "B", true, false, 0.3});
        expected.clear();
    }
    SECTION("the reverse road must be traversable") {
        graph.edges[Back].max_speed = 0.0;
        expected.clear();
    }
    SECTION("a step with a fixed route needs that route to be clear") {
        allow_detour = false;
        expected.clear();
    }
    SECTION("stopping at the entrance leaves the pocket obstructed") {
        planned.nodes = {Pocket, Junction};
        planned.edges = {Leave};
        expected.clear();
    }

    routing::Router router(graph, 1.0);
    const auto departure = service_departure_route(graph, router, planned, access, fleet, held, allow_detour);
    if (expected.empty()) {
        CHECK_FALSE(departure);
    } else {
        REQUIRE(departure);
        CHECK(departure->nodes == expected);
    }
}

TEST_CASE("A shared point departure preserves access for two waiting robots", "[shared-point-clearance]") {
    using namespace traffic;
    enum Node : std::uint32_t { Point, Access, Stop, Busy, Goal, West, North };
    enum Edge : std::uint32_t { Egress, Enter, Side, Onward, ToGoal, WestIn, NorthIn };
    Graph graph{.map_id = "queue", .version = 1};
    graph.nodes = {{"P", 0, -4}, {"J", 0, 0}, {"S", 4, 0}, {"B", 8, 0},
                   {"G", 12, 0}, {"W", -4, 0}, {"N", 0, 4}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"PJ", Point, Access, 4}, {"JP", Access, Point, 4},
                   {"JS", Access, Stop, 4}, {"SB", Stop, Busy, 4}, {"BG", Busy, Goal, 4},
                   {"WJ", West, Access, 4}, {"NJ", North, Access, 4}};
    const std::vector<TrafficOccupant> fleet{
        {"first", "queue", "P", true, true, 0.6}, {"late-west", "queue", "W", true, true, 0.6},
        {"late-north", "queue", "N", true, true, 0.6}, {"blocker", "queue", "B", true, true, 0.6}};
    std::map<std::string, ProtectedRoute> held;
    for (const auto& robot : fleet)
        held.emplace(robot.robot, ProtectedRoute{robot.robot, "test/0/s0", "queue", 1,
                                                {graph.node_index.at(robot.node)}, {}, 0});
    const ProtectedRoute planned{"first", "test/0/s1", "queue", 1,
                                 {Point, Access, Stop, Busy, Goal}, {Egress, Side, Onward, ToGoal}, 0};
    const std::array waiters{ParkingContinuation{West, Point, true, "late-west"},
                             ParkingContinuation{North, Point, true, "late-north"}};
    std::vector<std::uint32_t> parked;
    bool expect_exit = true;

    SECTION("both waiters retain a path to the common point") {}
    SECTION("the projected body reaches into the only entrance") {
        graph.nodes[Stop].x = 0.8;
        // Ребро J–S свободно, но корпус в S перекроет въезд из W и N.
        expect_exit = false;
    }
    SECTION("a permanent stop further ahead would trap the first robot") {
        parked.push_back(Busy);
        expect_exit = false;
    }

    routing::Router router(graph, 1);
    const GrantWindow window(graph, 1);
    const ServiceDepartureLimits limits{window, parked, waiters, [](auto node) { return node == Stop; }};
    const auto departure = service_departure_route(graph, router, planned, Access, fleet, held, true, &limits);
    REQUIRE(departure.has_value() == expect_exit);
    if (departure) CHECK(departure->nodes == std::vector<std::uint32_t>{Point, Access, Stop});
}
