#include "../support/GeometryFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <limits>

namespace traffic_planning_core::test {
namespace {

TEST_CASE("The environment rejects duplicate profiles and malformed contours", "[geometry][contract]") {
    const TrafficPlanner planner;
    auto bad = vehicle();
    bad.id = "invalid";
    bad.body.clear();
    const auto env = planner.prepare_environment({"map", 1, 1}, straight(), {vehicle(), bad, vehicle()});
    REQUIRE_FALSE(env);
    CHECK(reports(env.error(), NetworkError::InvalidProfile, "invalid"));
    CHECK(reports(env.error(), NetworkError::DuplicateId, "fork"));
}

TEST_CASE("A registered profile cannot silently fall back to a point probe", "[geometry][contract]") {
    const TrafficPlanner planner;
    const auto env = planner.prepare_environment({"map", 1, 1}, straight(), {vehicle()}).value();
    PlanningSnapshot snapshot{{env.id, 1}, {}, {}, {{"robot", "A", 1}}};
    const PlanningState state;
    const PlanningRequest request{env, snapshot, state};
    const MovementRequest candidate{"check", "robot", "B"};
    CHECK(planner.evaluate_route(request, candidate) == std::unexpected(PlanningError::UnknownProfile));
    auto& geometry = snapshot.robots.front().geometry;
    geometry = empty_robot();
    geometry->profile_id = "another";
    CHECK(planner.evaluate_route(request, candidate) == std::unexpected(PlanningError::UnknownProfile));
    geometry = empty_robot();
    geometry->loads.reset();
    CHECK(planner.evaluate_route(request, candidate) == std::unexpected(PlanningError::UnknownLoad));
    geometry = empty_robot();
    geometry->heading_rad.reset();
    CHECK(planner.evaluate_route(request, candidate) == std::unexpected(PlanningError::InvalidGeometry));
    geometry = empty_robot();
    CHECK(planner.evaluate_route(request, candidate)->geometry.has_value());
    snapshot.movements.push_back(candidate);
    CHECK(planner.plan(request) == std::unexpected(PlanningError::RoutingUnavailable));
}

TEST_CASE("Profile changes use a new environment without changing the existing one", "[geometry][contract]") {
    const TrafficPlanner planner;
    auto map = straight();
    map.zones = {{"wall", ZoneKind::Blocked, rectangle(1, 0.35, 2, 0.5)}};
    auto profile = vehicle();
    const auto old = planner.prepare_environment({"map", 1, 1}, map, {profile}).value();
    profile.margins.clearance_m = 0.1;
    const auto updated = planner.prepare_environment({"map", 1, 2}, map, {profile}).value();
    PlanningSnapshot snapshot{{old.id, 1}, {}, {}, {{"robot", "A", 1, {}, {}, empty_robot()}}};
    const MovementRequest candidate{"check", "robot", "B"};
    const PlanningState state;
    CHECK(planner.evaluate_route({old, snapshot, state}, candidate).has_value());
    CHECK(planner.evaluate_route({updated, snapshot, state}, candidate) ==
          std::unexpected(PlanningError::EnvironmentMismatch));
    snapshot.id.environment = updated.id;
    CHECK(planner.evaluate_route({updated, snapshot, state}, candidate) == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("A height restriction distinguishes missing evidence from a load that cannot fit", "[geometry][height]") {
    auto map = straight();
    map.edges[0].max_height = 1.;
    CHECK(probe(map).has_value());
    CHECK(probe(map, loaded_robot()) == std::unexpected(PlanningError::NoRoute));
    auto state = loaded_robot();
    state.loads->front().top_height_m.reset();
    CHECK(probe(map, state) == std::unexpected(PlanningError::MissingHeight));
    map.edges[0].min_device_height = 0.4;
    state = empty_robot();
    CHECK(probe(map, state) == std::unexpected(PlanningError::MissingHeight));
    state.device_height_m = 0.35;
    CHECK(probe(map, state) == std::unexpected(PlanningError::NoRoute));
    state.device_height_m = 0.4;
    CHECK(probe(map, state).has_value());
}

TEST_CASE("No-motion probes still check the occupied goal with the actual load", "[geometry][goal]") {
    auto input = straight();
    input.zones = {{"behind", ZoneKind::Blocked, rectangle(-0.74, -0.2, -0.6, 0.2)}};
    const auto arrived = probe(input, empty_robot(), vehicle(), "A").value();
    REQUIRE(arrived.geometry);
    CHECK(arrived.geometry->edges.empty());
    CHECK(arrived.geometry->at_goal.touches(rectangle(-0.1, -0.1, 0.1, 0.1)));
    CHECK(probe(input, loaded_robot(), vehicle(), "A") == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("The verified upper bound is used during missing load observations", "[geometry][contract]") {
    auto profile = vehicle();
    profile.possible_loads = {pallet()};
    const auto with_bound = probe(straight(), GeometryState{"fork", 0.}, profile).value();
    const auto known = probe(straight(), loaded_robot(), profile).value();
    CHECK(with_bound == known);
    CHECK(with_bound != probe(straight(), empty_robot(), profile).value());
}

} // namespace
} // namespace traffic_planning_core::test
