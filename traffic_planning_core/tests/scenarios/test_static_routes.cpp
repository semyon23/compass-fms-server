#include "../support/RouteFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

NetworkDefinition bypass() {
    return {
        .nodes = {{"A", {0, 0}}, {"M", {3, 0}}, {"B", {6, 0}}, {"D", {3, 4}}},
        .edges = {{"am", "A", "M"}, {"mb", "M", "B"}, {"ad", "A", "D"}, {"db", "D", "B"}}
    };
}

TEST_CASE("A one-way route cannot be reversed even within the same component", "[routes]") {
    auto input = two_way_road();
    input.edges = {{"am", "A", "M"}, {"mb", "M", "B"}};
    input.nodes.push_back({"island", {10, 0}});
    RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate().value().length_m == 3);
    fleet.robot().node_id = "B";
    CHECK(fleet.estimate("A") == std::unexpected(PlanningError::NoRoute));
    CHECK(fleet.estimate("island") == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("A legal detour is found during search when a short path is forbidden", "[routes]") {
    auto input = bypass();
    SECTION("edge closed in this direction") { input.edges[1].max_speed = 0; }
    SECTION("through traffic forbidden") { input.nodes[1].rules.through = false; }
    RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate().value().edges == std::vector<std::string>{"ad", "db"});
    CHECK(fleet.estimate("M").value().edges == std::vector<std::string>{"am"});
}

TEST_CASE("A terminal-only point may be a start or a goal but cannot be a shortcut", "[routes]") {
    auto input = bypass();
    input.nodes[1].rules.through = false;
    RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate("M").value().cost_seconds == 3);
    CHECK(fleet.estimate().value().cost_seconds == 10);
    fleet.robot().node_id = "M";
    CHECK(fleet.estimate().value().cost_seconds == 3);
}

TEST_CASE("A no-stop point is allowed inside a route but not at its end", "[routes]") {
    auto input = bypass();
    input.nodes[1].rules.stop = Permission::Forbidden;
    RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate("M") == std::unexpected(PlanningError::DestinationForbidden));
    CHECK(fleet.estimate().value().edges == std::vector<std::string>{"am", "mb"});
}

TEST_CASE("The cheapest station approach may differ from the closest and first listed", "[routes][stations]") {
    auto input = bypass();
    input.nodes.push_back({"isolated", {1, 0}});
    input.edges[0].cost = 6;
    input.stations = {{"P", StationKind::Parking, {3, 2}, {"isolated", "M", "D"}}};
    SECTION("best reachable approach") {
        RouteFixture fleet(std::move(input));
        CHECK(fleet.estimate("P").value().nodes == std::vector<std::string>{"A", "D"});
    }
    SECTION("one forbidden approach") {
        input.nodes[3].rules.destination = Permission::Forbidden;
        RouteFixture fleet(std::move(input));
        CHECK(fleet.estimate("P").value().nodes == std::vector<std::string>{"A", "M"});
    }
    SECTION("only forbidden approaches") {
        for (auto& node : input.nodes) node.rules.destination = Permission::Forbidden;
        RouteFixture fleet(std::move(input));
        CHECK(fleet.estimate("P") == std::unexpected(PlanningError::DestinationForbidden));
    }
}

TEST_CASE("A directly connected station keeps its own destination", "[routes][stations]") {
    auto input = bypass();
    input.stations.push_back({"charge", StationKind::Charging, {7, 0}, {"M"}});
    input.edges.push_back({"plug", "B", "charge"});
    const RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate("charge").value().nodes == std::vector<std::string>{"A", "M", "B", "charge"});
}

TEST_CASE("A penalty or low speed can make a longer path preferable", "[routes][cost]") {
    auto input = bypass();
    SECTION("route penalty") { input.edges[0].cost = 5; }
    SECTION("speed limit") { input.edges[1].max_speed = 0.25; }
    const RouteFixture fleet(std::move(input));
    const auto route = fleet.estimate().value();
    CHECK(route.nodes == std::vector<std::string>{"A", "D", "B"});
    CHECK(route.length_m == 10);
    CHECK(route.travel_time == 10000ms);
    CHECK(route.penalty_seconds == 0);
}

TEST_CASE("A polyline is measured along its shape instead of its chord", "[routes][cost]") {
    NetworkDefinition input{
        .nodes = {{"A", {0, 0}}, {"B", {6, 0}}},
        .edges = {{"curve", "A", "B", {{3, 4}}}, {"straight", "A", "B", {}, {}, 2}}
    };
    const RouteFixture fleet(std::move(input));
    const auto route = fleet.estimate().value();
    CHECK(route.edges == std::vector<std::string>{"straight"});
    CHECK(route.travel_time == 6000ms);
    CHECK(route.cost_seconds == 8);
}

TEST_CASE("A transit chain rounds travel time once and preserves every edge", "[routes][transit]") {
    for (const int count : {7, 20, 49}) {
        CAPTURE(count);
        NetworkDefinition input;
        input.nodes.push_back({"A", {0, 0}});
        for (int i = 1; i <= count; ++i) {
            input.nodes.push_back(transit("T" + std::to_string(i), {double(i) / (count + 1), 0}));
        }
        input.nodes.push_back({"B", {1, 0}});
        for (std::size_t i = 1; i < input.nodes.size(); ++i) {
            input.edges.push_back({std::to_string(i), input.nodes[i - 1].id, input.nodes[i].id});
        }
        input.edges[count / 2].cost = 1.5;
        RouteFixture fleet(std::move(input));
        fleet.robot().max_speed_mps = 3;
        const auto route = fleet.estimate().value();
        CHECK(route.travel_time == 333ms);
        CHECK(std::abs(route.cost_seconds - (1.5 + 1. / 3)) < 1e-12);
        REQUIRE(route.edges.size() == static_cast<std::size_t>(count + 1));
        for (std::size_t i = 0; i < route.edges.size(); ++i) {
            CHECK(route.edges[i] == std::to_string(i + 1));
        }
    }
}

TEST_CASE("Equivalent parallel edges are chosen reproducibly across map import order", "[routes]") {
    auto input = bypass();
    input.edges.push_back({"aa", "A", "M"});
    const RouteFixture first(input);
    std::ranges::reverse(input.edges);
    const RouteFixture second(std::move(input));
    CHECK(first.estimate().value().edges == std::vector<std::string>{"aa", "mb"});
    CHECK(first.estimate().value() == second.estimate().value());
}

TEST_CASE("A blocked polygon excludes a crossing even with both endpoints outside", "[routes][zones]") {
    auto input = bypass();
    input.zones = {{"closed", ZoneKind::Blocked, {{1, -0.5}, {2, -0.5}, {2, 0.5}, {1, 0.5}}}};
    const RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate().value().edges == std::vector<std::string>{"ad", "db"});
    CHECK(fleet.estimate("M") == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("Overlapping zones cap a whole affected edge using the lowest speed", "[routes][zones]") {
    auto input = two_way_road();
    input.zones = {{"outer", ZoneKind::SpeedLimit, {{-1, -1}, {4, -1}, {4, 1}, {-1, 1}}, 0.5},
                   {"inner", ZoneKind::SpeedLimit, {{1.1, -1}, {2, -1}, {2, 1}, {1.1, 1}}, 0.25}};
    input.edges[0].max_speed = 0.75;
    RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate().value().travel_time == 10000ms);
    fleet.robot().load_speed_limit_mps = 0.125;
    CHECK(fleet.estimate().value().travel_time == 24000ms);
}

TEST_CASE("Blocked zones respect the entire polyline including boundary contact", "[routes][zones]") {
    auto input = two_way_road();
    input.edges[0].shape = {{0.5, 1}};
    input.zones.push_back({"blocked", ZoneKind::Blocked, {{0, 1}, {1, 1}, {1, 2}, {0, 2}}});
    RouteFixture fleet(std::move(input));
    CHECK(fleet.estimate() == std::unexpected(PlanningError::NoRoute));
    fleet.robot().node_id = "B";
    CHECK(fleet.estimate("A").value().travel_time == 3000ms);
}

} // namespace
} // namespace traffic_planning_core::test
