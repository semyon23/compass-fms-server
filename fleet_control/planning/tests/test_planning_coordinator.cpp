#include "planning/PlanningCoordinator.hpp"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <string>
#include <vector>

namespace {

namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;
using fleet_control::planning::PlanningCoordinator;
using namespace std::chrono_literals;

const traffic::SnapshotId source{{"warehouse", 7, 3}, 42};

mission::AssignmentSnapshot work_queue() {
    mission::AssignmentSnapshot snapshot;
    snapshot.id = {"warehouse", 7, 42};
    auto& robot = snapshot.robots.emplace_back();
    robot.robot_id = "R1";
    robot.start_node_id = "A";
    robot.availability = mission::Availability::Ready;
    robot.allowed_mission_types = {mission::MissionType::Work};
    auto& job = snapshot.missions.emplace_back();
    job.mission_id = "M1";
    job.requirements.steps = {{"pickup", {{"B", {}}}, {}, {}}};
    return snapshot;
}

traffic::PlanningEnvironment warehouse() {
    const traffic::NetworkDefinition map{
        .nodes = {{"A", {0, 0}}, {"B", {4, 0}}},
        .edges = {{"ab", "A", "B", {}, 1.}}
    };
    const traffic::Polygon body{{-0.4, -0.3}, {0.4, -0.3}, {0.4, 0.3}, {-0.4, 0.3}};
    const traffic::GeometryProfile profile{"fork", {body}, {}, 0.6, {}, true};
    return traffic::TrafficPlanner{}.prepare_environment(source.environment, map, {profile}).value();
}

traffic::PlanningSnapshot departure() {
    traffic::PlanningSnapshot snapshot{source, 1s, {}};
    auto& robot = snapshot.robots.emplace_back();
    robot.robot_id = "R1";
    robot.node_id = "A";
    robot.max_speed_mps = 1.;
    robot.geometry = traffic::GeometryState{"fork", 0., std::vector<traffic::LoadFootprint>{}};
    robot.stationary = traffic::StationaryObservation{1, snapshot.now, 500ms, {0, 0}};
    snapshot.movements.push_back({"move", "R1", "B", traffic::RoutingWindow{10s, traffic::StopContext{}}});
    return snapshot;
}

TEST_CASE("Candidate preparation retains the traffic revision and the mission queue policy") {
    auto queue = work_queue();
    queue.missions.front().confirmed_skips = 1;
    const mission::PlanningOptions options{.protection_after_skips = 1};
    const auto batch = PlanningCoordinator{}.prepare_candidates(queue, source, options);

    REQUIRE(batch.has_value());
    CHECK(batch->traffic_source == source);
    CHECK(batch->selection.source == queue.id);
    CHECK(batch->selection.candidates == std::vector<mission::Candidate>{{"M1", "R1", "pickup", "B"}});
    REQUIRE(batch->selection.queue.size() == 1);
    CHECK(batch->selection.queue.front().rank.tier == mission::QueueTier::Protected);
    CHECK(queue.robots.front().availability == mission::Availability::Ready);
}

TEST_CASE("Candidate preparation rejects unrelated traffic observations") {
    auto other = source;
    SECTION("another map") { other.environment.map_id = "annex"; }
    SECTION("another map version") { ++other.environment.map_version; }
    SECTION("another observation") { ++other.sequence; }

    const auto batch = PlanningCoordinator{}.prepare_candidates(work_queue(), other, {});
    REQUIRE_FALSE(batch.has_value());
    CHECK(batch.error() == mission::PlanningError::SnapshotMismatch);
}

TEST_CASE("An expired assignment budget stays distinguishable from an empty queue") {
    const mission::PlanningOptions expired{.time_limit_reached = [] { return true; }};
    const auto batch = PlanningCoordinator{}.prepare_candidates(work_queue(), source, expired);
    REQUIRE_FALSE(batch.has_value());
    CHECK(batch.error() == mission::PlanningError::TimeLimit);
}

TEST_CASE("Traffic assessment can find a real route without granting a base or advancing state") {
    const auto snapshot = departure();
    const traffic::PlanningState state;
    const auto result = PlanningCoordinator{}.assess_traffic(warehouse(), snapshot, state, {256});

    REQUIRE(result.has_value());
    CHECK(result->source == source);
    REQUIRE(result->proposals.size() == 1);
    const auto& group = result->proposals.front();
    REQUIRE_FALSE(group.failure.has_value());
    CHECK(group.routes.at("R1").route.edges == std::vector<std::string>{"ab"});
    CHECK(result->plans.empty());
    CHECK(result->reservations.robots.at("R1").committed.empty());
    CHECK(state == traffic::PlanningState{});
}

TEST_CASE("Traffic assessment preserves an issued base when no new movement is requested") {
    auto snapshot = departure();
    snapshot.movements.clear();
    snapshot.robots.front().stationary.reset();
    auto& execution = snapshot.executions.emplace_back();
    execution.id = {source.environment, "R1", "order", "drive", 1};
    execution.origin = "A";
    execution.edges = {"ab"};
    execution.base_end = 1;
    execution.max_observation_age = 500ms;
    execution.surroundings.emplace();
    execution.observation = traffic::MotionObservation{
        execution.id, 1, snapshot.now, 0, "A", {}, {}, 0., traffic::MotionStatus::Ready, true, true};

    const auto result = PlanningCoordinator{}.assess_traffic(warehouse(), snapshot, {}, {256});
    REQUIRE(result.has_value());
    CHECK(result->plans.empty());
    const auto& records = result->reservations.robots.at("R1");
    REQUIRE(records.route.has_value());
    CHECK(records.route->execution == execution.id);
    CHECK(records.route->base_end == execution.base_end);
    CHECK(records.route->edges == execution.edges);
    CHECK_FALSE(records.committed.empty());
}

TEST_CASE("Traffic assessment preserves an exhausted group budget without granting movement") {
    const auto result = PlanningCoordinator{}.assess_traffic(warehouse(), departure(), {}, {0});
    REQUIRE(result.has_value());
    REQUIRE(result->proposals.size() == 1);
    CHECK(result->proposals.front().failure == traffic::PlanningError::SearchLimitReached);
    CHECK(result->plans.empty());
}

TEST_CASE("Traffic assessment rejects another environment revision or an old snapshot") {
    auto snapshot = departure();
    traffic::PlanningState state;
    auto expected = traffic::PlanningError::EnvironmentMismatch;
    SECTION("changed profiles") { ++snapshot.id.environment.revision; }
    SECTION("newer result already applied") {
        state.last_applied = source;
        ++state.last_applied->sequence;
        expected = traffic::PlanningError::StaleSnapshot;
    }

    const auto result = PlanningCoordinator{}.assess_traffic(warehouse(), snapshot, state, {256});
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error() == expected);
}

} // namespace
