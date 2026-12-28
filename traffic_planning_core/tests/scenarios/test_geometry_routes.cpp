#include "../support/GeometryFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

namespace traffic_planning_core::test {
namespace {

using Catch::Approx;
using namespace std::chrono_literals;

NetworkDefinition two_paths() {
    return {.nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"D", {0, -2}}, {"E", {4, -2}}},
            .edges = {{"ab", "A", "B"}, {"ad", "A", "D"}, {"de", "D", "E"}, {"eb", "E", "B"}}};
}

TEST_CASE("Sweeps intersect between routes without a shared node or overlapping goal", "[geometry][crossing]") {
    auto input = straight();
    input.nodes.push_back({"S", {2, -2}});
    input.nodes.push_back({"N", {2, 2}});
    input.edges.push_back({"sn", "S", "N"});
    const TrafficPlanner planner;
    const auto env = planner.prepare_environment({"map", 1, 1}, input, {vehicle()}).value();
    auto vertical = empty_robot();
    vertical.heading_rad = quarter_turn_rad;
    const PlanningSnapshot snapshot{{env.id, 1}, {}, {},
        {{"one", "A", 1, {}, {}, empty_robot()}, {"two", "S", 1, {}, {}, vertical}}};
    const PlanningState state;
    const PlanningRequest request{env, snapshot, state};
    const auto first = planner.evaluate_route(request, {"probe", "one", "B"}).value();
    const auto second = planner.evaluate_route(request, {"probe", "two", "N"}).value();
    REQUIRE(first.geometry);
    REQUIRE(second.geometry);
    CHECK(first.geometry->edges.front().overlaps(second.geometry->edges.front()));
    CHECK_FALSE(first.geometry->at_goal.overlaps(second.geometry->at_goal));
}

TEST_CASE("A loaded robot detours around an obstacle missed by the reference line", "[geometry][route]") {
    auto input = two_paths();
    input.zones = {{"wall", ZoneKind::Blocked, rectangle(1.4, 0.35, 2.4, 0.6)}};
    CHECK(probe(input).value().edges == std::vector<std::string>{"ab"});
    const auto loaded = probe(input, loaded_robot()).value();
    CHECK(loaded.edges == std::vector<std::string>{"ad", "de", "eb"});
    REQUIRE(loaded.geometry->edges.size() == loaded.edges.size());
    for (const auto& area : loaded.geometry->edges) CHECK_FALSE(area.touches(input.zones[0].vertices));
}

TEST_CASE("The load reaches a speed zone before the reference point and changes route cost", "[geometry][speed]") {
    auto input = straight();
    input.zones = {{"slow", ZoneKind::SpeedLimit, rectangle(4.41, -0.1, 4.5, 0.1), 0.5}};
    CHECK(probe(input).value().travel_time == 4000ms);
    CHECK(probe(input, loaded_robot()).value().travel_time == 8000ms);
    auto alternatives = two_paths();
    alternatives.zones = {{"slow", ZoneKind::SpeedLimit, rectangle(1, 0.35, 2, 0.4), 0.25}};
    CHECK(probe(alternatives, loaded_robot()).value().travel_time == 8000ms);
}

TEST_CASE("A star preserves two approaches when only the longer one can leave without turning", "[geometry][route]") {
    NetworkDefinition input{
        .nodes = {{"A", {0, 0}}, {"M", {2, 0}}, {"D", {2, -2}}, {"B", {2, 2}}},
        .edges = {{"am", "A", "M"}, {"ad", "A", "D"}, {"dm", "D", "M"}, {"mb", "M", "B"}}
    };
    CHECK(probe(input).value().edges == std::vector<std::string>{"am", "mb"});
    input.nodes[1].rules.rotation = Permission::Forbidden;
    CHECK(probe(input).value().edges == std::vector<std::string>{"ad", "dm", "mb"});
}

TEST_CASE("A turn at the start is checked even if both endpoint poses are clear", "[geometry][route]") {
    NetworkDefinition input{
        .nodes = {{"A", {0.8, 0}}, {"B", {0.8, 3}}},
        .edges = {{"ab", "A", "B"}},
        .zones = {{"wall", ZoneKind::Blocked, rectangle(-1, -0.2, 0, 0.2)}}
    };
    CHECK(probe(input).has_value());
    CHECK(probe(input, loaded_robot()) == std::unexpected(PlanningError::NoRoute));
    auto aligned = loaded_robot();
    aligned.heading_rad = quarter_turn_rad;
    CHECK(probe(input, aligned).has_value());
}

TEST_CASE("A continuous transit bend changes orientation without an in-place turn", "[geometry][transit]") {
    NetworkDefinition input{
        .nodes = {{"A", {0, 0}}, transit("T", {2, 0}), {"B", {2, 2}}},
        .edges = {{"at", "A", "T"}, {"tb", "T", "B"}}
    };
    const auto route = probe(input).value();
    REQUIRE(route.geometry->edges.size() == 2);
    CHECK(route.geometry->at_goal.project(0).minimum == Approx(1.7));
    CHECK(route.geometry->at_goal.project(quarter_turn_rad).maximum == Approx(2.4));
    input.zones.push_back({"inside-turn", ZoneKind::Blocked, rectangle(1, 0.31, 1.05, 0.32)});
    CHECK(probe(input) == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("Polyline bends check the path between the map endpoints", "[geometry][route]") {
    auto input = straight();
    input.edges.front().shape = {{2, 2}};
    input.zones.push_back({"obstacle", ZoneKind::Blocked, rectangle(1.95, 2.15, 2.05, 2.2)});
    CHECK(probe(input) == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("Tangential reverse and global sideways travel preserve actual body orientation", "[geometry][route]") {
    auto input = straight();
    auto state = loaded_robot();
    SECTION("reverse") {
        input.edges.front().heading_reference = HeadingReference::Tangential;
        input.edges.front().heading = std::numbers::pi;
        state.heading_rad = std::numbers::pi;
        const auto route = probe(input, state).value();
        CHECK(route.geometry->at_goal.project(0).maximum == Approx(4.75));
        CHECK(route.geometry->at_goal.project(0).minimum == Approx(3.55));
    }
    SECTION("lateral") {
        input.edges.front().heading = quarter_turn_rad;
        state.heading_rad = quarter_turn_rad;
        const auto route = probe(input, state).value();
        CHECK(route.geometry->at_goal.project(0).maximum == Approx(4.4));
        CHECK(route.geometry->at_goal.project(quarter_turn_rad).minimum == Approx(-0.75));
    }
}

TEST_CASE("Contour corridors check the left and right sides of a displaced footprint", "[geometry][corridor]") {
    auto profile = vehicle();
    profile.body = {rectangle(-0.4, -0.1, 0.4, 0.45)};
    auto input = straight();
    input.edges[0].corridor = EdgeCorridor{0.5, 0.2, CorridorReference::Contour};
    CHECK(probe(input, empty_robot(), profile).has_value());
    input.edges[0].corridor = EdgeCorridor{0.2, 0.5, CorridorReference::Contour};
    CHECK(probe(input, empty_robot(), profile) == std::unexpected(PlanningError::NoRoute));
    input.edges[0].corridor = EdgeCorridor{0.05, 0.05, CorridorReference::Center};
    CHECK(probe(input, empty_robot(), profile).has_value());
    profile.margins.deviation_m = 0.06;
    CHECK(probe(input, empty_robot(), profile) == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("A robot without in-place rotation can follow a continuous bend", "[geometry][rotation]") {
    auto profile = vehicle();
    profile.can_rotate_in_place = false;
    auto input = straight();
    input.nodes[1].position = {2, 2};
    CHECK(probe(input, empty_robot(), profile) == std::unexpected(PlanningError::NoRoute));
    input.edges[0].shape = {{2, 0}};
    CHECK(probe(input, empty_robot(), profile).has_value());
    input.edges[0].max_rotation_speed = 0;
    CHECK(probe(input, empty_robot(), profile) == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("Missing height on a candidate does not hide a feasible detour", "[geometry][route]") {
    auto input = two_paths();
    input.edges[0].max_height = 1.5;
    auto profile = vehicle();
    profile.height_m.reset();
    CHECK(probe(input, empty_robot(), profile).value().edges == std::vector<std::string>{"ad", "de", "eb"});
}

TEST_CASE("The separation along a lane is measured between the protected overhangs", "[geometry][gap]") {
    const auto body = make_footprint(vehicle(), loaded_robot()).value();
    const auto lead = occupy(body, {{3, 0}, 0}).value();
    const auto following = occupy(body, {{1, 0}, 0}).value();
    CHECK(lead.project(0).minimum - following.project(0).maximum == Approx(0.8));
    CHECK_FALSE(lead.overlaps(following));
}

} // namespace
} // namespace traffic_planning_core::test
