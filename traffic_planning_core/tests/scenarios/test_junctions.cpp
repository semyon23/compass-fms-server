#include "../support/AdmissionFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

NetworkDefinition crossing(double x = 4.2) {
    auto map = timed_path();
    map.nodes.push_back({"S", {x, -4}});
    map.nodes.push_back({"N", {x, 4}});
    map.edges.push_back({"sn", "S", "N"});
    return map;
}

TEST_CASE("The conflict index follows the road shape between distant stops", "[junction]") {
    auto map = crossing(-4.);
    map.edges.back().shape = {{2., -2.}, {2., 2.}};
    const auto env = TrafficPlanner{}.prepare_environment({"map", 1, 1}, map, {vehicle()}).value();
    const auto& graph = env.network();
    const auto road = graph.nodes.at("A").outgoing_transitions.front();
    const auto turn = graph.nodes.at("S").outgoing_transitions.front();
    CHECK(graph.crossing_paths.at(road).conflicts == std::vector{turn});
    CHECK(graph.crossing_paths.at(turn).conflicts == std::vector{road});
    CHECK_FALSE(graph.obstructs_crossing(graph.nodes.at("B"), location(5).area));
}

TEST_CASE("A load swings into a nearby stop only when the turn is possible", "[junction]") {
    NetworkDefinition map{.nodes = {{"A", {-4, 1.1}}, {"B", {1.1, 1.1}}, {"C", {5, 1.1}},
                                    {"S", {-4, 0}}, {"X", {0, 0}}, {"N", {0, 4}}},
                          .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"sx", "S", "X"}, {"xn", "X", "N"}}};
    auto profile = vehicle();
    profile.possible_loads = {{rectangle(0., -.18, 1.8, .18), {}, 1.}};
    const auto obstructed = [&] {
        const auto env = TrafficPlanner{}.prepare_environment({"map", 1, 1}, map, {profile}).value();
        const auto& graph = env.network();
        return graph.obstructs_crossing(graph.nodes.at("B"), location(1.1, 1.1).area);
    };
    CHECK(obstructed());
    map.nodes[4].rules.rotation = Permission::Forbidden;
    CHECK_FALSE(obstructed());
}

TEST_CASE("A crossing without a common node needs clearance before a second job exists", "[junction]") {
    SippFixture fleet(crossing());
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    CHECK(choice(fleet, "R1", {1}).base_end == 1);
    fleet.robot().geometry = loaded_robot();
    CHECK(fleet.assess().visits[1].stop == StopReason::Junction);
    CHECK(choice(fleet, "R1", {1}).base_end == 0);
    CHECK(choice(fleet).base_end == 2);
    fleet.context().first_blocked_edge = 1;
    CHECK(choice(fleet).required.empty());
}

TEST_CASE("The waiting and destination checks use the same crossing footprint", "[junction]") {
    SippFixture fleet(crossing());
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    fleet.robot().geometry = loaded_robot();
    CHECK_FALSE(fleet.search("B"));
    CHECK_FALSE(probe(crossing(), loaded_robot()));
    REQUIRE(probe(crossing()));
    fleet.block_lane("bc", {0ms, 8s});
    const auto trip = fleet.search("C").value();
    REQUIRE(trip.schedule->visits.size() == 3);
    CHECK(trip.schedule->visits[0].departure > 0ms);
    CHECK(trip.schedule->visits[1].arrival == trip.schedule->visits[1].departure);
}

TEST_CASE("The transverse vehicle must actually fit the crossing road", "[junction]") {
    auto map = crossing();
    auto wide = vehicle();
    wide.id = "wide";
    wide.body = {rectangle(-.4, -.6, .4, .6)};
    SECTION("wider robot is allowed only on the crossing") {
        map.edges[0].corridor = EdgeCorridor{.45, .45, CorridorReference::Contour};
    }
    SECTION("wider robot is forbidden on the crossing") {
        map.edges.back().corridor = EdgeCorridor{.45, .45, CorridorReference::Contour};
    }
    const auto environment = TrafficPlanner{}.prepare_environment({"map", 1, 1}, map, {vehicle(), wide}).value();
    const auto& graph = environment.network();
    CHECK(graph.obstructs_crossing(graph.nodes.at("B"), location(5).area) == !map.edges.back().corridor);
}

TEST_CASE("Only eligible transverse vehicles can obstruct a stop on a height-limited road", "[junction]") {
    auto map = crossing();
    map.edges.back().min_device_height = .5;
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    fleet.robot().geometry = loaded_robot();
    fleet.robot().geometry->device_height_m = .3;
    CHECK(choice(fleet, "R1", {1}).base_end == 1);
    fleet.robot().geometry->device_height_m = .5;
    CHECK(choice(fleet, "R1", {1}).base_end == 0);
}

TEST_CASE("A single road can cross itself without a shared node", "[junction]") {
    NetworkDefinition map{.nodes = {{"A", {-4, 0}}, {"B", {.5, 0}}, {"C", {4, 0}},
                                    {"D", {0, -4}}, {"E", {0, 4}}},
                          .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"}, {"de", "D", "E"}}};
    SippFixture fleet(map);
    REQUIRE(fleet.environment.network().sections.size() == 1);
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    CHECK(fleet.assess().visits[1].stop == StopReason::Junction);
    CHECK(choice(fleet, "R1", {1}).base_end == 0);
    CHECK(choice(fleet).base_end == 2);
}

TEST_CASE("A turn without a junction and a closed crossing do not prohibit a stop", "[junction]") {
    auto map = crossing();
    map.edges.back().max_speed = 0.;
    map.nodes[2].position = {5, 5};
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    fleet.robot().geometry = loaded_robot();
    CHECK(choice(fleet, "R1", {1}).base_end == 1);
}

TEST_CASE("A merge must have an exit but can be crossed without a manual zone", "[junction]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {5, -4}});
    map.edges.push_back({"pb", "P", "B"});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    CHECK(fleet.assess().visits[1].stop == StopReason::Junction);
    CHECK(choice(fleet, "R1", {1}).required.empty());
    CHECK(choice(fleet).base_end == 2);
    CHECK(fleet.probe("B") == std::unexpected(PlanningError::DestinationForbidden));
    fleet.set_path("R1", "B", {"bc"}, 0);
    CHECK(choice(fleet).base_end == 1);
}

TEST_CASE("Two nearby crossings are cleared in one grant if a pallet cannot fit between them", "[junction]") {
    auto map = crossing();
    map.nodes.push_back({"U", {5.9, -4}});
    map.nodes.push_back({"V", {5.9, 4}});
    map.edges.push_back({"uv", "U", "V"});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    CHECK(choice(fleet, "R1", {1}).base_end == 1);
    fleet.robot().geometry->pending_loads = {pallet()};
    CHECK(choice(fleet, "R1", {1}).base_end == 0);
    CHECK(choice(fleet).base_end == 2);
}

TEST_CASE("A changed load on another robot widens its crossing only for the current snapshot", "[junction]") {
    SippFixture fleet(crossing());
    fleet.set_path("R1", "A", {"ab", "bc"}, 0);
    fleet.add_idle("R2", "S", {4.2, -4});
    auto& other = *fleet.snapshot.robots.back().geometry;
    REQUIRE(choice(fleet, "R1", {1}).base_end == 1);
    other.pending_loads = {{rectangle(-.4, -.7, .4, .7), {}, 1.}};
    CHECK(choice(fleet, "R1", {1}).base_end == 0);
    other.pending_loads.clear();
    CHECK(choice(fleet, "R1", {1}).base_end == 1);
}

} // namespace
} // namespace traffic_planning_core::test
