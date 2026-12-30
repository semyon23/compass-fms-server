#include "mission_planning_core/MissionPlanner.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <limits>
#include <string>

namespace {

using namespace mission_planning_core;
using namespace std::chrono_literals;

AssignmentSnapshot warehouse() {
    AssignmentSnapshot snapshot;
    snapshot.id = {"warehouse", 7, 42};
    snapshot.calculation_time = QueueTime{120s};

    RobotSnapshot robot;
    robot.robot_id = "R1";
    robot.start_node_id = "A";
    robot.availability = Availability::Ready;
    robot.allowed_mission_types = {MissionType::Work};
    snapshot.robots.push_back(robot);

    MissionRequest mission;
    mission.mission_id = "M1";
    mission.queued_at = QueueTime{30s};
    mission.confirmed_skips = 1;
    mission.requirements.steps = {
        {"pickup", {{"B", {}}, {"C", {}}}, {}, {}},
        {"delivery", {{"D", {}}}, {}, {}}
    };
    snapshot.missions.push_back(mission);
    return snapshot;
}

PairEstimate approach(const AssignmentSnapshot& snapshot) {
    return {snapshot.id, {"M1", "R1", "pickup", "B"}, ApproachCost{4s, 2.5}};
}

void expect_invalid_snapshot(const AssignmentSnapshot& snapshot, PlanningError error) {
    const MissionPlanner planner;
    CHECK(planner.prepare_candidates(snapshot) == std::unexpected(error));
    CHECK(planner.assign(snapshot) == std::unexpected(error));
}

TEST_CASE("An empty cycle preserves the source and has no implicit state", "[planner]") {
    const MissionPlanner planner;
    AssignmentSnapshot snapshot;
    snapshot.id = {"warehouse", 7, 42};
    const auto first = planner.prepare_candidates(snapshot).value();
    CHECK(first.source == snapshot.id);
    CHECK(first.candidates.empty());
    CHECK(first.exclusions.empty());

    const auto result = planner.assign(snapshot).value();
    CHECK(result.source == snapshot.id);
    CHECK(result.status == AssignmentStatus::Complete);
    CHECK(result.assignments.empty());
    CHECK(result.estimates_needed.empty());
    CHECK(result.waiting.empty());

    const auto other = AssignmentSnapshot{{"another map", 1, 42}, {}, {}, {}, {}};
    CHECK(planner.assign(other).value().source == other.id);
    CHECK(planner.assign(snapshot).value().source == first.source);
}

TEST_CASE("A fleet with an empty queue needs no routes", "[planner]") {
    auto snapshot = warehouse();
    snapshot.missions.clear();
    const MissionPlanner planner;
    CHECK(planner.prepare_candidates(snapshot).value().candidates.empty());
    CHECK(planner.assign(snapshot).value().assignments.empty());
}

TEST_CASE("No robots leaves work queued without changing history or the requested robot", "[planner]") {
    auto snapshot = warehouse();
    snapshot.robots.clear();
    auto addressed = snapshot.missions.front();
    addressed.mission_id = "M2";
    addressed.requested_robot_id = "R2";
    snapshot.missions.push_back(addressed);

    const MissionPlanner planner;
    CHECK(planner.prepare_candidates(snapshot).value().candidates.empty());
    for (int attempt = 0; attempt < 2; ++attempt) {
        const auto result = planner.assign(snapshot).value();
        CHECK(result.source == snapshot.id);
        CHECK(result.assignments.empty());
        CHECK(result.estimates_needed.empty());
        REQUIRE(result.waiting.size() == 2);
        CHECK(result.waiting.front().mission_id == "M1");
        CHECK(result.waiting.front().reason == WaitReason::NoAvailableRobot);
        CHECK(result.waiting.back().mission_id == "M2");
        CHECK(result.waiting.back().reason == WaitReason::RequestedRobotUnavailable);
    }
    const auto& original = snapshot.missions.back();
    CHECK(original.queued_at == QueueTime{30s});
    CHECK(original.confirmed_skips == 1);
    CHECK(original.requested_robot_id == "R2");
}

TEST_CASE("The map id is required for both operations", "[snapshot]") {
    auto snapshot = warehouse();
    snapshot.id.map_id.clear();
    expect_invalid_snapshot(snapshot, PlanningError::MissingMapId);
}

TEST_CASE("A robot can only occur once in a snapshot", "[snapshot]") {
    auto snapshot = warehouse();
    SECTION("missing identifier") {
        snapshot.robots.front().robot_id.clear();
        expect_invalid_snapshot(snapshot, PlanningError::MissingRobotId);
    }
    SECTION("duplicate identifier") {
        snapshot.robots.push_back(snapshot.robots.front());
        expect_invalid_snapshot(snapshot, PlanningError::DuplicateRobotId);
    }
}

TEST_CASE("A mission can only occur once in a snapshot", "[snapshot]") {
    auto snapshot = warehouse();
    SECTION("missing identifier") {
        snapshot.missions.front().mission_id.clear();
        expect_invalid_snapshot(snapshot, PlanningError::MissingMissionId);
    }
    SECTION("duplicate identifier") {
        snapshot.missions.push_back(snapshot.missions.front());
        expect_invalid_snapshot(snapshot, PlanningError::DuplicateMissionId);
    }
}

TEST_CASE("Each mission step has a target and distinct physical arrival nodes", "[snapshot]") {
    auto snapshot = warehouse();
    auto& steps = snapshot.missions.front().requirements.steps;
    SECTION("no steps") { steps.clear(); }
    SECTION("no target") { steps.front().target_id.clear(); }
    SECTION("no arrival for later step") { steps.back().arrivals.clear(); }
    SECTION("empty node") { steps.front().arrivals.front().node_id.clear(); }
    SECTION("ambiguous approach") { steps.front().arrivals.back().node_id = "B"; }
    expect_invalid_snapshot(snapshot, PlanningError::InvalidTarget);
}

TEST_CASE("An exclusion identifies a known pair and gives a reason", "[snapshot]") {
    auto snapshot = warehouse();
    snapshot.pair_constraints.push_back({"M1", "R1", "previous supplier"});
    auto& constraint = snapshot.pair_constraints.front();
    SECTION("unknown mission") { constraint.mission_id = "M2"; }
    SECTION("unknown robot") { constraint.robot_id = "R2"; }
    SECTION("missing reason") { constraint.reason.clear(); }
    expect_invalid_snapshot(snapshot, PlanningError::InvalidConstraint);
}

TEST_CASE("A missing route estimate cannot become a zero cost route", "[estimate]") {
    const PairEstimate estimate;
    REQUIRE(std::holds_alternative<EstimateIssue>(estimate.value));
    CHECK(std::get<EstimateIssue>(estimate.value) == EstimateIssue::Unknown);
}

TEST_CASE("A foreign or stale estimate invalidates the batch", "[estimate]") {
    const auto snapshot = warehouse();
    std::array estimates{approach(snapshot), approach(snapshot)};
    estimates.back().candidate.arrival_node_id = "C";
    auto& source = estimates.back().source;
    SECTION("other map") { source.map_id = "other"; }
    SECTION("other map version") { ++source.map_version; }
    SECTION("other planning cycle") { --source.sequence; }
    CHECK(MissionPlanner{}.assign(snapshot, estimates) == std::unexpected(PlanningError::SnapshotMismatch));
}

TEST_CASE("The estimate must identify one approach to the first target", "[estimate]") {
    const auto snapshot = warehouse();
    std::array estimates{approach(snapshot)};
    auto& candidate = estimates.front().candidate;
    SECTION("unknown robot") { candidate.robot_id = "R2"; }
    SECTION("unknown mission") { candidate.mission_id = "M2"; }
    SECTION("other target") { candidate.target_id = "another pickup"; }
    SECTION("wrong approach") { candidate.arrival_node_id = "D"; }
    SECTION("later step") {
        candidate.target_id = "delivery";
        candidate.arrival_node_id = "D";
    }
    CHECK(MissionPlanner{}.assign(snapshot, estimates) == std::unexpected(PlanningError::UnknownCandidate));
}

TEST_CASE("Two estimates for the same approach in one batch are ambiguous", "[estimate]") {
    const auto snapshot = warehouse();
    std::array estimates{approach(snapshot), approach(snapshot)};
    estimates.front().value = ApproachLowerBound{2s};
    CHECK(MissionPlanner{}.assign(snapshot, estimates) == std::unexpected(PlanningError::DuplicateEstimate));
}

TEST_CASE("Time and distance must be finite and nonnegative", "[estimate]") {
    const auto snapshot = warehouse();
    std::array estimates{approach(snapshot)};
    auto& value = estimates.front().value;
    SECTION("negative lower bound") { value = ApproachLowerBound{-1ms}; }
    SECTION("negative approach time") { value = ApproachCost{-1ms, 1}; }
    SECTION("negative distance") { value = ApproachCost{1s, -1}; }
    SECTION("infinite distance") { value = ApproachCost{1s, std::numeric_limits<double>::infinity()}; }
    SECTION("undefined distance") { value = ApproachCost{1s, std::numeric_limits<double>::quiet_NaN()}; }
    CHECK(MissionPlanner{}.assign(snapshot, estimates) == std::unexpected(PlanningError::InvalidEstimate));
}

TEST_CASE("Two approaches to one station compete only after both estimates are settled", "[planner]") {
    const auto snapshot = warehouse();
    std::array estimates{approach(snapshot), approach(snapshot)};
    estimates.back().candidate.arrival_node_id = "C";
    std::string selected = "B";
    SECTION("no route information") { estimates.back().value = EstimateIssue::Unknown; selected.clear(); }
    SECTION("temporary conflict") { estimates.back().value = EstimateIssue::TemporarilyBlocked; }
    SECTION("no path in the window") { estimates.back().value = EstimateIssue::NoPathInWindow; }
    SECTION("search stopped early") { estimates.back().value = EstimateIssue::SearchLimit; selected.clear(); }
    SECTION("optimistic arrival") { estimates.back().value = ApproachLowerBound{0ms}; selected.clear(); }
    SECTION("already there") { estimates.back().value = ApproachCost{0ms, 0}; selected = "C"; }

    const MissionPlanner planner;
    const auto prepared = planner.prepare_candidates(snapshot).value();
    CHECK(prepared.source == snapshot.id);
    CHECK(prepared.candidates == std::vector<Candidate>{approach(snapshot).candidate, estimates.back().candidate});
    CHECK(prepared.exclusions.empty());
    const auto result = planner.assign(snapshot, estimates).value();
    CHECK(result.source == snapshot.id);
    if (selected.empty()) {
        CHECK(result.status == AssignmentStatus::NeedsEstimates);
        CHECK(result.assignments.empty());
        CHECK(result.estimates_needed == std::vector<Candidate>{estimates.back().candidate});
    } else {
        CHECK(result.status == AssignmentStatus::Complete);
        REQUIRE(result.assignments.size() == 1);
        CHECK(result.assignments.front().candidate.arrival_node_id == selected);
    }
}

TEST_CASE("An empty address is distinct from an automatic mission", "[snapshot]") {
    auto snapshot = warehouse();
    snapshot.missions.front().requested_robot_id = "";
    expect_invalid_snapshot(snapshot, PlanningError::InvalidRequestedRobotId);
}

TEST_CASE("Capacity is derived from distinct robot load positions", "[snapshot]") {
    auto snapshot = warehouse();
    auto& robot = snapshot.robots.front();
    CHECK(robot.load_capacity() == 0);
    robot.capabilities.load_positions = {"front", "rear"};
    CHECK(robot.load_capacity() == 2);
    SECTION("empty position") { robot.capabilities.load_positions.back().clear(); }
    SECTION("repeated position") { robot.capabilities.load_positions.back() = "front"; }
    expect_invalid_snapshot(snapshot, PlanningError::InvalidLoadPosition);
}

TEST_CASE("Missing mass is reported by mission, step and operation even without a load id", "[mass]") {
    auto snapshot = warehouse();
    snapshot.robots.clear();
    Load known;
    known.mass_kg = 0;
    auto& steps = snapshot.missions.front().requirements.steps;
    steps.front().load_operations = {{LoadAction::Pick, known}, {LoadAction::Pick, {}}};
    steps.back().load_operations = {{LoadAction::Drop, {}}};
    const auto result = MissionPlanner{}.assign(snapshot).value();
    const std::vector<MissingLoadMass> expected{{"M1", 0, 1}, {"M1", 1, 0}};
    CHECK(result.missing_masses == expected);
    REQUIRE(result.waiting.size() == 1);
    CHECK(result.waiting.front().reason == WaitReason::NoAvailableRobot);
}

} // namespace
