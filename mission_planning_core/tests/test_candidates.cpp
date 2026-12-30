#include "Fleet.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>

namespace {

using namespace test_fleet;

TEST_CASE("Queue priority never removes feasible pairs or assigns a robot during preparation", "[candidates]") {
    Fleet fleet;
    fleet.snapshot.robots.push_back(ready("R2"));
    fleet.snapshot.missions.push_back(job("M2"));
    fleet.mission().priority = MissionPriority::Critical;
    fleet.snapshot.missions.back().confirmed_skips = 2;

    const auto result = fleet.candidates();
    CHECK(result.source == fleet.snapshot.id);
    CHECK(result.exclusions.empty());
    CHECK(result.candidates == std::vector<Candidate>{
        {"M1", "R1", "source", "A"}, {"M1", "R2", "source", "A"},
        {"M2", "R1", "source", "A"}, {"M2", "R2", "source", "A"}});
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.missions);
    CHECK(fleet.candidates().candidates == result.candidates);
    const auto pending = MissionPlanner{}.assign(fleet.snapshot).value();
    CHECK(pending.status == AssignmentStatus::NeedsEstimates);
    CHECK(pending.assignments.empty());
    CHECK(pending.estimates_needed == result.candidates);
}

TEST_CASE("An addressed job never falls back to another robot", "[candidates]") {
    Fleet fleet;
    fleet.snapshot.robots.push_back(ready("R2"));
    fleet.mission().requested_robot_id = "R1";
    auto expected = ExclusionReason::Busy;
    SECTION("working") { fleet.robot().availability = Availability::Busy; }
    SECTION("charging") {
        fleet.robot().availability = Availability::Charging;
        expected = ExclusionReason::Charging;
    }
    SECTION("unknown") {
        fleet.robot().availability = Availability::Unknown;
        expected = ExclusionReason::UnknownAvailability;
    }
    SECTION("offline") {
        fleet.robot().availability = Availability::Unavailable;
        fleet.robot().unavailability_reason = "NO_CONNECTION";
        expected = ExclusionReason::Unavailable;
    }
    SECTION("absent from this map snapshot") {
        fleet.robot().robot_id = "R3";
        expected = ExclusionReason::RequestedRobotMissing;
    }
    SECTION("no confirmed start") {
        fleet.robot().start_node_id.reset();
        expected = ExclusionReason::MissingStart;
    }
    const auto result = fleet.candidates();
    CHECK(result.candidates.empty());
    REQUIRE(result.exclusions.size() == 1);
    CHECK(result.exclusions.front().robot_id == "R1");
    CHECK(result.exclusions.front().reason == expected);
    CHECK(result.exclusions.front().detail == fleet.robot().unavailability_reason);
}

TEST_CASE("Addressing restricts only that job and does not reserve the requested robot", "[candidates]") {
    Fleet fleet;
    fleet.snapshot.robots.push_back(ready("R2"));
    fleet.snapshot.missions.push_back(job("M2"));
    fleet.mission().requested_robot_id = "R2";
    CHECK(fleet.candidates().candidates == std::vector<Candidate>{
        {"M1", "R2", "source", "A"}, {"M2", "R1", "source", "A"}, {"M2", "R2", "source", "A"}});
}

TEST_CASE("An explicit pair restriction applies before routing and carries its reason", "[candidates]") {
    Fleet fleet;
    fleet.snapshot.robots.push_back(ready("R2"));
    fleet.snapshot.missions.push_back(job("M2"));
    fleet.mission().requested_robot_id = "R1";
    fleet.snapshot.pair_constraints = {{"M1", "R1", "PREVIOUS_SUPPLIER"}};
    const auto result = fleet.candidates();
    CHECK(result.candidates == std::vector<Candidate>{
        {"M2", "R1", "source", "A"}, {"M2", "R2", "source", "A"}});
    CHECK(result.exclusions == std::vector<CandidateExclusion>{
        {"M1", "R1", ExclusionReason::PairRestricted, "PREVIOUS_SUPPLIER", {}}});
}

TEST_CASE("Permission to travel to a charger does not allow work or parking", "[candidates]") {
    Fleet fleet;
    fleet.robot().allowed_mission_types = {MissionType::Charging};
    auto charge = job("M2");
    charge.type = MissionType::Charging;
    auto parking = job("M3");
    parking.type = MissionType::Parking;
    fleet.snapshot.missions.push_back(charge);
    fleet.snapshot.missions.push_back(parking);
    auto result = fleet.candidates();
    CHECK(result.candidates == std::vector<Candidate>{{"M2", "R1", "source", "A"}});
    REQUIRE(result.exclusions.size() == 2);
    CHECK(result.exclusions.front().reason == ExclusionReason::MissionTypeNotAllowed);

    fleet.robot().allowed_mission_types.clear();
    CHECK(fleet.candidates().candidates.empty());
}

TEST_CASE("Only compatible approaches to the first target reach the route evaluator", "[candidates]") {
    Fleet fleet;
    fleet.robot().capabilities.robot_class = "CARRIER";
    fleet.robot().capabilities.equipment = {"lift"};
    fleet.robot().capabilities.transfers = {{"roller", "left"}, {"fork", "right"}};
    fleet.first().arrivals = {{"Z", {}}, {"B", {}}, {"A", {}}};
    auto& closed = fleet.station();
    SECTION("access list") { closed.allowed_robot_ids = {"R2"}; }
    SECTION("explicitly empty access list") { closed.allowed_robot_ids.emplace(); }
    SECTION("robot class") { closed.allowed_robot_classes = {"TUGGER"}; }
    SECTION("equipment") { closed.required_equipment = {"lift", "fork"}; }
    SECTION("method and side must match the same device") {
        closed.transfer_method = "roller";
        closed.transfer_side = "right";
    }
    const auto result = fleet.candidates();
    CHECK(result.exclusions.empty());
    CHECK(result.candidates == std::vector<Candidate>{
        {"M1", "R1", "source", "A"}, {"M1", "R1", "source", "B"}});
}

TEST_CASE("Every step needs at least one usable arrival", "[candidates]") {
    Fleet fleet;
    fleet.mission().requirements.steps.push_back({"delivery", {{"D", {}}}, {}, {}});
    auto& last = fleet.mission().requirements.steps.back();
    last.arrivals.front().station.required_equipment = {"winch"};
    const auto denied = fleet.candidates();
    CHECK(denied.candidates.empty());
    REQUIRE(denied.exclusions.size() == 1);
    CHECK(denied.exclusions.front().step_index == 1);
    CHECK(denied.exclusions.front().reason == ExclusionReason::MissingEquipment);

    last.arrivals.push_back({"E", {}});
    CHECK(fleet.candidates().candidates == std::vector<Candidate>{{"M1", "R1", "source", "A"}});
}

TEST_CASE("Action scope and parameters must match a single supported signature", "[candidates]") {
    Fleet fleet;
    fleet.robot().capabilities.actions = {
        {"scan", ActionScope::Node, {"id", "format"}}, {"scan", ActionScope::Edge, {"side"}}};
    fleet.first().required_actions = {{"scan", ActionScope::Node, {"format"}}};
    CHECK(fleet.candidates().candidates.size() == 1);

    auto expected = ExclusionReason::UnsupportedAction;
    SECTION("missing scope") { fleet.first().required_actions.front().scope = ActionScope::Zone; }
    SECTION("parameters cannot be combined") { fleet.first().required_actions.front().parameter_keys.push_back("side"); }
    SECTION("station denies action") {
        fleet.station().allowed_actions = {"measure"};
        expected = ExclusionReason::StationAction;
    }
    SECTION("mission equipment") {
        fleet.mission().requirements.required_equipment = {"camera"};
        expected = ExclusionReason::MissingEquipment;
    }
    const auto result = fleet.candidates();
    REQUIRE(result.exclusions.size() == 1);
    CHECK(result.exclusions.front().reason == expected);
    CHECK(result.candidates.empty());
}

TEST_CASE("Independent exclusions and arrival order do not affect other jobs", "[candidates]") {
    Fleet fleet;
    fleet.snapshot.robots.push_back(ready("R2"));
    fleet.snapshot.missions.push_back(job("M2"));
    fleet.snapshot.pair_constraints = {{"M1", "R1", "STALE"}, {"M1", "R1", "BLOCKED"}};
    fleet.robot().start_node_id = "";
    fleet.first().arrivals.push_back({"B", {}});
    const auto result = fleet.candidates();
    CHECK(result.candidates == std::vector<Candidate>{
        {"M1", "R2", "source", "A"}, {"M1", "R2", "source", "B"}, {"M2", "R2", "source", "A"}});
    REQUIRE(result.exclusions.size() == 2);
    CHECK(result.exclusions.front().reason == ExclusionReason::MissingStart);
    fleet.robot().start_node_id = "start";
    const auto after = fleet.candidates();
    REQUIRE(after.exclusions.size() == 1);
    CHECK(after.exclusions.front().detail == "BLOCKED");
    std::ranges::reverse(fleet.snapshot.pair_constraints);
    std::ranges::reverse(fleet.first().arrivals);
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.missions);
    CHECK(fleet.candidates().candidates == after.candidates);
    CHECK(fleet.candidates().exclusions == after.exclusions);
}

} // namespace
