#include "../support/MotionFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <limits>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("Only the physical body can cover a route without a declared corridor", "[motion][progress]") {
    MotionFixture fleet;
    fleet.execution().position_tolerance_m.reset();
    fleet.robot().geometry = loaded_robot();
    fleet.snapshot.minimum_robot_gap_m = .3;
    fleet.on_edge(0, {2, .24});
    const auto progress = fleet.assess();
    REQUIRE(progress.accepted);
    CHECK(progress.edge_progress_m == 2.);
    CHECK(progress.accepted->position == Point{2, .24});
    fleet.on_edge(0, {2, .31});
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
}

TEST_CASE("An explicit asymmetric corridor limits progress on the confirmed edge", "[motion][progress]") {
    auto map = timed_path();
    map.edges[0].corridor = EdgeCorridor{.25, .04, CorridorReference::Center};
    MotionFixture fleet(map);
    fleet.execution().position_tolerance_m.reset();
    fleet.on_edge(0, {2, .2});
    CHECK(fleet.assess().accepted.has_value());
    fleet.on_edge(0, {2, -.2});
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
    fleet.on_edge(0, {2, .26});
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
}

TEST_CASE("Rechecking a prior turn uses the heading from its own State", "[motion][progress]") {
    MotionFixture fleet(timed_path(), 2);
    fleet.execution().position_tolerance_m.reset();
    fleet.robot().node_id = fleet.sample().node_id = "B";
    fleet.sample().visit = 1;
    fleet.sample().position = Point{4.65, 0.};
    fleet.sample().status = MotionStatus::Moving;
    REQUIRE(fleet.assess().accepted);
    fleet.accept();
    ++fleet.sample().sequence;
    fleet.robot().geometry->heading_rad = quarter_turn_rad;
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
    fleet.sample().position = Point{5., 0.};
    CHECK(fleet.assess().accepted.has_value());
}

TEST_CASE("A fresh pose revises a 15 second route to 13 seconds remaining", "[motion][time]") {
    MotionFixture fleet;
    fleet.snapshot.now = 0ms;
    fleet.sample().observed_at = 0ms;
    const auto initial = fleet.assess();
    CHECK(initial.travel_time == 15s);
    CHECK(initial.arrival_at == 15s);
    CHECK(initial.remaining_m == 12);
    fleet.accept();
    fleet.snapshot.now = 4s;
    ++fleet.sample().sequence;
    fleet.sample().observed_at = 4s;
    fleet.on_edge(0, {2, 0}, 0.1);
    const auto result = fleet.assess();
    CHECK(result == fleet.assess());
    CHECK(result.remaining_m == 10);
    CHECK(result.edge_progress_m == 2);
    CHECK(result.travel_time == 13s);
    CHECK(result.arrival_at == 17s);
    REQUIRE(result.visits.size() == 3);
    CHECK(result.visits[0].arrival_at == 7s);
    CHECK(result.visits[1].arrival_at == 13s);
    CHECK(result.visits[2].arrival_at == 17s);
    CHECK(fleet.plan()->plans.empty());
}

TEST_CASE("A repeated state cannot refresh its own timestamp or move the robot", "[motion][progress]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0});
    fleet.accept();
    fleet.snapshot.now += 400ms;
    fleet.sample().observed_at = fleet.snapshot.now;
    const auto repeat = fleet.assess();
    CHECK(repeat.accepted->observed_at == 4s);
    CHECK(repeat.remaining_m == 10);
    CHECK(repeat.arrival_at == 17400ms);
    fleet.snapshot.now += 101ms;
    const auto stale = fleet.assess();
    CHECK(stale.issue == MotionIssue::StaleObservation);
    CHECK_FALSE(stale.accepted);
    CHECK_FALSE(stale.arrival_at);
    CHECK_FALSE(stale.furthest_stop);
    fleet.accept();
    CHECK(fleet.state.observations.at("R1").observed_at == 4s);
}

TEST_CASE("Sequence reuse with different content and backwards progress are rejected", "[motion][progress]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0});
    fleet.accept();
    SECTION("same sequence") {
        fleet.sample().position = Point{3, 0};
        CHECK(fleet.assess().issue == MotionIssue::InvalidObservation);
        return;
    }
    SECTION("older sequence") { --fleet.sample().sequence; }
    SECTION("older sample time") { ++fleet.sample().sequence; fleet.sample().observed_at -= 1ms; }
    SECTION("older position") { ++fleet.sample().sequence; fleet.sample().position = Point{1, 0}; }
    CHECK(fleet.assess().issue == MotionIssue::RegressingProgress);
}

TEST_CASE("A second visit to the same node is distinct from its first occurrence", "[motion][progress]") {
    auto map = timed_path();
    map.edges[2] = {"cb", "C", "B"};
    map.edges.push_back({"bd", "B", "D"});
    MotionFixture fleet(std::move(map), 4);
    fleet.on_edge(3, {6, 0});
    CHECK(fleet.assess().remaining_m == 6);
    fleet.accept();
    ++fleet.sample().sequence;
    fleet.on_edge(1, {6, 0});
    CHECK(fleet.assess().issue == MotionIssue::RegressingProgress);
}

TEST_CASE("The observation must match the order step revision robot and map", "[motion][progress]") {
    MotionFixture fleet;
    auto& id = fleet.sample().execution;
    SECTION("order") { id.order_id = "other"; }
    SECTION("step") { id.step_id = "other"; }
    SECTION("revision") { --id.revision; }
    SECTION("robot") { id.robot_id = "other"; }
    SECTION("environment") { ++id.environment.map_version; }
    const auto report = fleet.assess();
    CHECK(report.issue == MotionIssue::WrongExecution);
    CHECK_FALSE(report.arrival_at);
    CHECK(report.base_needs_review);
}

TEST_CASE("Disconnected unlocalized missing and future states do not predict an exit", "[motion][progress]") {
    MotionFixture fleet;
    SECTION("disconnected") { fleet.sample().connected = false; CHECK(fleet.assess().issue == MotionIssue::Disconnected); }
    SECTION("lost localization") { fleet.sample().localized = false; CHECK(fleet.assess().issue == MotionIssue::Unlocalized); }
    SECTION("missing") { fleet.execution().observation.reset(); CHECK(fleet.assess().issue == MotionIssue::MissingObservation); }
    SECTION("future") { fleet.sample().observed_at += 1ms; CHECK(fleet.assess().issue == MotionIssue::InvalidObservation); }
    SECTION("invalid speed") {
        fleet.sample().speed_mps = std::numeric_limits<double>::quiet_NaN();
        CHECK(fleet.assess().issue == MotionIssue::InvalidObservation);
    }
    const auto report = fleet.assess();
    CHECK_FALSE(report.travel_time);
    CHECK_FALSE(report.arrival_at);
    CHECK_FALSE(report.furthest_stop);
    CHECK(report.review_at == fleet.snapshot.now);
}

TEST_CASE("Progress outside the issued base or on the wrong edge never advances the prefix", "[motion][progress]") {
    MotionFixture fleet;
    fleet.on_edge(1, {6, 0});
    CHECK(fleet.assess().issue == MotionIssue::OutsideBase);
    fleet.on_edge(0, {2, 0});
    fleet.sample().edge_id = "bc";
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
    fleet.sample().edge_id = "ab";
    fleet.sample().position = Point{2, 0.03};
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
}

TEST_CASE("The remaining distance follows the polyline and accepts a shared shape vertex once", "[motion][progress]") {
    auto map = straight();
    map.edges[0].shape = {{0, 2}, {4, 2}};
    MotionFixture fleet(map);
    fleet.on_edge(0, {1, 2.01});
    CHECK(fleet.assess().remaining_m == Catch::Approx(5.));
    fleet.on_edge(0, {4, 2});
    CHECK(fleet.assess().remaining_m == Catch::Approx(2.));
}

TEST_CASE("A self-crossing trajectory cannot choose the later projection silently", "[motion][progress]") {
    auto map = straight();
    map.edges[0].shape = {{4, 4}, {0, 4}};
    MotionFixture fleet(map);
    fleet.on_edge(0, {2, 2});
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
}

TEST_CASE("Only applied feedback records checked progress and a second receipt is idempotent", "[motion][feedback]") {
    MotionFixture fleet;
    const auto result = fleet.plan().value();
    CHECK(fleet.state.observations.empty());
    const auto ignored = fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Discarded});
    REQUIRE(ignored);
    CHECK(ignored->observations.empty());
    const ExecutionFeedback accepted{result.source, ApplicationStatus::Applied};
    const auto next = fleet.planner.apply_feedback(fleet.state, result, accepted).value();
    CHECK(next.observations.at("R1") == fleet.sample());
    CHECK(fleet.planner.apply_feedback(next, result, accepted).value() == next);
}

TEST_CASE("Updating the unissued path cannot rewind a step or replay its previous revision", "[motion][progress]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0});
    fleet.accept();
    ++fleet.sample().sequence;
    ++fleet.execution().id.revision;
    fleet.sample().execution = fleet.execution().id;
    SECTION("regression on a new revision") {
        fleet.on_edge(0, {1, 0});
        CHECK(fleet.assess().issue == MotionIssue::RegressingProgress);
    }
    SECTION("previous revision") {
        fleet.on_edge(0, {3, 0});
        CHECK(fleet.assess().remaining_m == 9);
        fleet.accept();
        --fleet.execution().id.revision;
        fleet.sample().execution = fleet.execution().id;
        ++fleet.sample().sequence;
        CHECK(fleet.assess().issue == MotionIssue::RegressingProgress);
    }
}

TEST_CASE("A newer snapshot computed before feedback cannot overwrite confirmed progress", "[motion][feedback]") {
    MotionFixture fleet;
    fleet.snapshot.id.sequence = 101;
    const auto delayed = fleet.plan().value();
    fleet.snapshot.id.sequence = 100;
    fleet.on_edge(0, {2, 0});
    fleet.accept();
    const ExecutionFeedback accepted{delayed.source, ApplicationStatus::Applied};
    CHECK(fleet.planner.apply_feedback(fleet.state, delayed, accepted) ==
          std::unexpected(PlanningError::FeedbackMismatch));
}

TEST_CASE("Starting in Transit needs a confirmed approach and the matching exit", "[motion][progress]") {
    MotionFixture fleet(two_way_road());
    fleet.execution().origin = fleet.sample().node_id = fleet.robot().node_id = "M";
    fleet.execution().edges = {"mb"};
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
    fleet.robot().incoming_edge_id = "bm";
    CHECK(fleet.assess().issue == MotionIssue::UncertainPosition);
    fleet.robot().incoming_edge_id = "am";
    CHECK(fleet.assess().remaining_m == 2);
}

TEST_CASE("An operation cannot start between nodes", "[motion][progress]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0}, 0);
    fleet.sample().status = MotionStatus::Operating;
    CHECK(fleet.assess().issue == MotionIssue::InvalidObservation);
}

TEST_CASE("A disconnected robot does not erase the other robots forecast", "[motion][progress]") {
    MotionFixture fleet;
    auto other = fleet.execution();
    other.id.robot_id = other.observation->execution.robot_id = "R2";
    auto robot = fleet.robot();
    robot.robot_id = "R2";
    fleet.snapshot.robots.push_back(robot);
    fleet.snapshot.executions.push_back(other);
    fleet.sample().connected = false;
    const auto result = fleet.plan().value();
    REQUIRE(result.motion.size() == 2);
    CHECK(result.motion.front().issue == MotionIssue::Disconnected);
    CHECK(result.motion.back().travel_time == 15s);
    CHECK(result.plans.empty());
    fleet.accept();
    CHECK_FALSE(fleet.state.observations.contains("R1"));
    CHECK(fleet.state.observations.contains("R2"));
}

TEST_CASE("Broken routes duplicate executions and invalid limits are rejected", "[motion][input]") {
    MotionFixture fleet;
    SECTION("invalid position tolerance") {
        fleet.execution().position_tolerance_m = -0.01;
        CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidMotionLimits));
        return;
    }
    SECTION("negative time") {
        fleet.snapshot.now = -1ms;
        CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidMotionLimits));
        return;
    }
    SECTION("duplicate") { fleet.snapshot.executions.push_back(fleet.execution()); }
    SECTION("disconnected route") { fleet.execution().edges[1] = "cd"; }
    SECTION("unknown edge") { fleet.execution().edges[0] = "missing"; }
    SECTION("invalid base") { fleet.execution().base_end = 4; }
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidExecution));
}

} // namespace
} // namespace traffic_planning_core::test
