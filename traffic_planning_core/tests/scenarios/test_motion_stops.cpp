#include "../support/MotionFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

OccupiedArea obstacle_at(double x, double y = 0) {
    return occupy(make_footprint(vehicle(), empty_robot()).value(), {{x, y}, 0}).value();
}

NetworkDefinition curved_exit(int count) {
    NetworkDefinition map;
    map.nodes.push_back({"C", {3, 0}});
    for (int i = 1; i <= count; ++i) {
        const auto angle = quarter_turn_rad * i / (count + 1);
        map.nodes.push_back(transit("T" + std::to_string(i), {3 * std::cos(angle), 3 * std::sin(angle)}));
    }
    map.nodes.push_back({"D", {0, 3}});
    map.nodes.push_back({"E", {-3, 3}});
    for (std::size_t i = 1; i < map.nodes.size(); ++i) {
        map.edges.push_back({std::to_string(i), map.nodes[i - 1].id, map.nodes[i].id});
    }
    return map;
}

TEST_CASE("A clear route has one candidate per legal stop beyond the issued prefix", "[motion][stop]") {
    MotionFixture fleet(timed_path(), 2);
    const auto report = fleet.assess();
    REQUIRE(report.visits.size() == 4);
    CHECK(report.visits[0].stop == StopReason::AlreadyIssued);
    CHECK(report.visits[1].stop == StopReason::AlreadyIssued);
    CHECK(report.visits[2].stop == StopReason::Candidate);
    CHECK(report.furthest_stop == 3);
    CHECK_FALSE(report.base_needs_review);
    CHECK(fleet.execution().base_end == 2);
    CHECK(fleet.plan()->plans.empty());
}

TEST_CASE("Braking accounts for age reaction acceleration deceleration and reserve", "[motion][stop]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0});
    fleet.sample().observed_at = 3900ms;
    CHECK(fleet.assess().review_at == 4400ms);
    fleet.execution().max_observation_age = 5s;
    const auto report = fleet.assess();
    REQUIRE(report.stopping_distance_m);
    CHECK(*report.stopping_distance_m == Catch::Approx(0.9));
    REQUIRE(report.review_at);
    CHECK(*report.review_at <= 5800ms);
    CHECK(*report.review_at >= 5799ms);
    fleet.execution().braking->possible_acceleration_mps2 = 1;
    CHECK(*fleet.assess().stopping_distance_m == Catch::Approx(1.29));
    CHECK(fleet.assess().review_at < report.review_at);
    fleet.on_edge(0, {4, 0});
    const auto late = fleet.assess();
    CHECK(late.visits.front().stop == StopReason::InsufficientDistance);
    CHECK(late.base_needs_review);
    CHECK(late.review_at == fleet.snapshot.now);
    CHECK_FALSE(late.furthest_stop);
    CHECK(fleet.execution().base_end == 1);
}

TEST_CASE("Unknown speed braking or surroundings cannot prove a future stop", "[motion][stop]") {
    MotionFixture fleet;
    SECTION("unknown speed") { fleet.sample().speed_mps.reset(); }
    SECTION("missing braking") { fleet.execution().braking.reset(); }
    SECTION("missing surroundings") { fleet.execution().surroundings.reset(); }
    const auto report = fleet.assess();
    CHECK_FALSE(report.furthest_stop);
    CHECK(report.travel_time == 15s);
    CHECK(report.visits[1].stop == StopReason::InsufficientData);
    CHECK(report.base_needs_review);
    CHECK(report.review_at == fleet.snapshot.now);
}

TEST_CASE("A route without geometry only provides a time estimate", "[motion][stop]") {
    MotionFixture fleet;
    const auto env = fleet.planner.prepare_environment(fleet.environment.id, timed_path()).value();
    fleet.robot().geometry.reset();
    const auto report = fleet.planner.plan({env, fleet.snapshot, fleet.state}).value().motion.at(0);
    CHECK(report.travel_time == 15s);
    CHECK_FALSE(report.furthest_stop);
    CHECK(report.base_needs_review);
}

TEST_CASE("A stationary robot can hold its confirmed position without claiming an extension", "[motion][stop]") {
    MotionFixture fleet(timed_path(), 0);
    fleet.execution().braking.reset();
    CHECK(fleet.assess().furthest_stop == 0);
    fleet.sample().speed_mps.reset();
    CHECK_FALSE(fleet.assess().furthest_stop);
}

TEST_CASE("A stop prohibition does not close a through path", "[motion][stop]") {
    auto map = timed_path();
    map.nodes[1].rules.stop = Permission::Forbidden;
    MotionFixture fleet(map, 0);
    CHECK(fleet.assess().visits[1].stop == StopReason::StopForbidden);
    CHECK(fleet.assess().furthest_stop == 3);
    fleet.context().first_blocked_edge = 1;
    CHECK(fleet.assess().furthest_stop == 0);
}

TEST_CASE("The tail has to clear the turn regardless of transit point density", "[motion][stop]") {
    for (int count : {7, 20, 49}) {
        CAPTURE(count);
        MotionFixture fleet(curved_exit(count), 0);
        fleet.robot().geometry->heading_rad = quarter_turn_rad;
        fleet.context().no_stop_areas = {rectangle(0.55, 2.9, 0.65, 3.1)};
        const auto d = static_cast<std::size_t>(count + 1);
        CHECK(fleet.assess().visits[d].stop == StopReason::Candidate);
        fleet.robot().geometry = loaded_robot();
        fleet.robot().geometry->heading_rad = quarter_turn_rad;
        const auto loaded = fleet.assess();
        REQUIRE(loaded.visits.size() == d + 2);
        for (std::size_t i = 1; i < d; ++i) CHECK(loaded.visits[i].stop == StopReason::Transit);
        CHECK(loaded.visits[d].stop == StopReason::ConflictArea);
        CHECK(loaded.furthest_stop == d + 1);
        fleet.context().first_blocked_edge = d;
        const auto closed = fleet.assess();
        CHECK(closed.furthest_stop == 0);
        CHECK(closed.visits.back().stop == StopReason::BlockedPath);
        CHECK_FALSE(closed.arrival_at);
    }
}

TEST_CASE("A required exit prevents holding at the mouth of a dead end", "[motion][stop]") {
    NetworkDefinition map{.nodes = {{"n021", {0, 0}}, {"n053", {5, 0}}, {"n079", {8, 0}}},
                          .edges = {{"approach", "n021", "n053"}, {"exit", "n053", "n079"}}};
    MotionFixture fleet(map, 0);
    fleet.context().required_exits = {obstacle_at(5)};
    CHECK(fleet.assess().visits[1].stop == StopReason::RequiredExit);
    CHECK(fleet.assess().furthest_stop == 2);
    fleet.context().first_blocked_edge = 1;
    CHECK(fleet.assess().furthest_stop == 0);
    fleet.context().required_exits.clear();
    CHECK(fleet.assess().furthest_stop == 1);
}

TEST_CASE("A blocked swept path cannot be skipped to reach a clear endpoint", "[motion][stop]") {
    MotionFixture fleet;
    fleet.context().occupied = {obstacle_at(6.5)};
    const auto report = fleet.assess();
    CHECK(report.furthest_stop == 1);
    CHECK(report.visits[2].stop == StopReason::BlockedPath);
    CHECK(report.visits[3].stop == StopReason::BlockedPath);
    CHECK_FALSE(report.arrival_at);
    CHECK(report.travel_time == 15s);
    CHECK_FALSE(report.base_needs_review);
    fleet.execution().base_end = 2;
    const auto changed = fleet.assess();
    CHECK(changed.base_needs_review);
    CHECK_FALSE(changed.furthest_stop);
    CHECK(changed.review_at == fleet.snapshot.now);
}

TEST_CASE("An obstacle behind the confirmed position does not block the rest of the leg", "[motion][stop]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0});
    fleet.context().occupied = {obstacle_at(0.8)};
    CHECK(fleet.assess().furthest_stop == 3);
    fleet.robot().geometry = loaded_robot();
    fleet.context().occupied = {obstacle_at(1)};
    CHECK(fleet.assess().base_needs_review);
    CHECK_FALSE(fleet.assess().furthest_stop);
}

TEST_CASE("Position and heading tolerances extend the holding area", "[motion][stop]") {
    auto map = straight();
    SECTION("position") { map.nodes.back().position_tolerance = PositionTolerance{0.12, 0.04, 0.}; }
    SECTION("heading") { map.nodes.back().heading_tolerance = 0.3; }
    MotionFixture fleet(map, 0);
    fleet.context().no_stop_areas = {rectangle(4.49, -0.05, 4.5, 0.05)};
    CHECK(fleet.assess().visits[1].stop == StopReason::ConflictArea);
    CHECK(fleet.assess().furthest_stop == 0);
}

TEST_CASE("An observation without exact coordinates retains the node tolerance", "[motion][stop]") {
    auto map = straight();
    map.nodes.front().position_tolerance = PositionTolerance{0.12, 0.04, 0.};
    MotionFixture fleet(map, 0);
    fleet.context().no_stop_areas = {rectangle(-0.55, -0.05, -0.49, 0.05)};
    CHECK(fleet.assess().base_needs_review);
    fleet.sample().position = Point{0, 0};
    CHECK_FALSE(fleet.assess().base_needs_review);
}

TEST_CASE("An unconfirmed command keeps the issued prefix and prevents a new extension", "[motion][stop]") {
    MotionFixture fleet;
    fleet.execution().command_pending = true;
    const auto report = fleet.assess();
    CHECK(report.furthest_stop == 1);
    CHECK(report.visits[2].stop == StopReason::PendingCommand);
    CHECK_FALSE(report.arrival_at);
    CHECK(report.review_at == fleet.snapshot.now);
    CHECK(fleet.plan()->plans.empty());
}

TEST_CASE("A stopped leader cannot be assumed to leave after a nominal travel time", "[motion][stop]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0}, 0);
    SECTION("waiting") { fleet.sample().status = MotionStatus::Waiting; }
    SECTION("interruption") { fleet.sample().status = MotionStatus::Interrupted; }
    const auto report = fleet.assess();
    CHECK(report.travel_time == 13s);
    CHECK_FALSE(report.arrival_at);
    CHECK_FALSE(report.furthest_stop);
    CHECK(report.visits.front().stop == StopReason::Interrupted);
    CHECK(report.base_needs_review);
}

TEST_CASE("Malformed context cannot hide a conflict", "[motion][stop]") {
    MotionFixture fleet;
    SECTION("blocked index out of bounds") { fleet.context().first_blocked_edge = 3; }
    SECTION("invalid area") { fleet.context().no_stop_areas = {{{0, 0}, {1, 0}}}; }
    SECTION("empty occupancy") { fleet.context().occupied.emplace_back(); }
    SECTION("empty exit") { fleet.context().required_exits.emplace_back(); }
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidExecution));
}

} // namespace
} // namespace traffic_planning_core::test
