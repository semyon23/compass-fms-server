#include "SlotCase.hpp"

#include <limits>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

TEST_CASE("Only explicit service requests can trigger a trip", "[slots]") {
    SlotCase data(0, 1);
    const auto result = data.solve();
    CHECK(result.source == data.snapshot.id);
    CHECK(result.status == AssignmentStatus::Complete);
    CHECK(result.assignments.empty());
    CHECK(result.estimates_needed.empty());
    CHECK(result.waiting.empty());
}

TEST_CASE("A robot without a permitted parking place stays queued", "[slots]") {
    SlotCase data(1, 0);
    const auto result = data.solve();
    CHECK(result.status == AssignmentStatus::Complete);
    CHECK(result.assignments.empty());
    expect_slot_wait(result, "Q1", WaitReason::NoCompatibleSlot);
}

TEST_CASE("Only a free physical place is available, even with a verified route", "[slots]") {
    SlotCase data(1, 1);
    data.route(1, 1, 1s);
    SECTION("reserved") { data.slot(1).state = SlotState::Reserved; }
    SECTION("occupied") { data.slot(1).state = SlotState::Occupied; }
    SECTION("uncertain") { data.slot(1).state = SlotState::Unknown; }
    const auto result = data.solve();
    CHECK(result.status == AssignmentStatus::Complete);
    CHECK(result.assignments.empty());
    CHECK(result.estimates_needed.empty());
    expect_slot_wait(result, "Q1", WaitReason::NoFreeSlot);
}

TEST_CASE("Two arrivals at one place never turn it into two places", "[slots]") {
    SlotCase data(2, 1);
    data.slot(1).arrivals.push_back({"N2", {}});
    for (auto& request : data.snapshot.requests) request.permitted.push_back({"S1", "N2"});
    data.route(1, 1, 2s);
    data.route(1, 1, 3s, 1, 1);
    data.route(2, 1, 4s);
    data.route(2, 1, 1s, 1, 1);
    const auto result = data.solve();
    CHECK(result.status == AssignmentStatus::Complete);
    CHECK(allocations(result) == std::vector{data.candidate(2, 1, 1)});
    expect_slot_wait(result, "Q1", WaitReason::SlotAssignedElsewhere);
    CHECK(data.slot(1).state == SlotState::Free);
    CHECK(allocations(data.solve()) == allocations(result));
}

TEST_CASE("Group parking leaves a constrained robot its only reachable place", "[slots]") {
    SlotCase data(2, 2);
    data.request(2).permitted = {{"S1", "N1"}};
    data.route(1, 1, 1s);
    data.route(1, 2, 30s);
    data.route(2, 1, 3s);
    data.route(2, 2, 0ms);
    const auto result = data.solve();
    CHECK(allocations(result) == std::vector{data.candidate(1, 2), data.candidate(2, 1)});
    CHECK(result.waiting.empty());
}

TEST_CASE("One service request selects exactly one place by arrival time and empty distance", "[slots]") {
    SlotCase data(1, 3);
    data.route(1, 1, 2s, 5);
    data.route(1, 2, 2s, 3);
    data.route(1, 3, 3s, 1);
    CHECK(allocations(data.solve()) == std::vector{data.candidate(1, 2)});
}

TEST_CASE("Arrival checks use the same station and robot rules as production work", "[slots]") {
    SlotCase data(1, 2);
    auto& request = data.request(1);
    auto& station = data.slot(1).arrivals.front().station;
    SECTION("Control withheld entry or exit clearance") { request.permitted = {{"S2", "N2"}}; }
    SECTION("robot outside the allowed group") { station.allowed_robot_ids = {"R2"}; }
    SECTION("explicitly empty access list") { station.allowed_robot_ids.emplace(); }
    SECTION("unsupported robot class") { station.allowed_robot_classes = {"TUG"}; }
    SECTION("missing equipment") { station.required_equipment = {"receiver"}; }
    SECTION("unsupported operation") { data.slot(1).required_actions = {{"dock", ActionScope::Node, {}}}; }
    SECTION("wrong operation scope") {
        data.slot(1).required_actions = {{"dock", ActionScope::Node, {}}};
        request.robot.capabilities.actions = {{"dock", ActionScope::Edge, {}}};
    }
    SECTION("station denies action") {
        data.slot(1).required_actions = {{"dock", ActionScope::Node, {}}};
        request.robot.capabilities.actions = data.slot(1).required_actions;
        station.allowed_actions = {"scan"};
    }
    SECTION("a charger cannot replace parking") { data.slot(1).type = MissionType::Charging; }
    data.route(1, 1, 0ms);
    const auto initial = data.solve();
    CHECK(initial.status == AssignmentStatus::NeedsEstimates);
    CHECK(initial.estimate_request == EstimateRequest::Initial);
    CHECK(initial.estimates_needed == std::vector{data.candidate(1, 2)});
    data.route(1, 2, 5s);
    CHECK(allocations(data.solve()) == std::vector{data.candidate(1, 2)});
}

TEST_CASE("A service trip requires a ready robot and separate permission for its type", "[slots]") {
    SlotCase data(1, 1, MissionType::Charging);
    auto& robot = data.request(1).robot;
    SECTION("busy") { robot.availability = Availability::Busy; }
    SECTION("charging") { robot.availability = Availability::Charging; }
    SECTION("unknown") { robot.availability = Availability::Unknown; }
    SECTION("no localization") { robot.start_node_id.reset(); }
    SECTION("work only") { robot.allowed_mission_types = {MissionType::Work}; }
    SECTION("parking only") { robot.allowed_mission_types = {MissionType::Parking}; }
    data.route(1, 1, 1ms);
    const auto result = data.solve();
    CHECK(result.assignments.empty());
    CHECK(result.estimates_needed.empty());
    expect_slot_wait(result, "Q1", WaitReason::RequestedRobotUnavailable);
}

TEST_CASE("A request with no clearance cannot be granted by an estimate alone", "[slots]") {
    SlotCase data(1, 1);
    data.request(1).permitted.clear();
    data.route(1, 1, 1ms);
    const auto result = data.solve();
    CHECK(result.assignments.empty());
    expect_slot_wait(result, "Q1", WaitReason::NoCompatibleSlot);
}

TEST_CASE("An allowed charger approach is requested once and remains tied to that node", "[slots]") {
    SlotCase data(1, 1, MissionType::Charging);
    auto& slot = data.slot(1);
    slot.required_actions = {{"startCharging", ActionScope::Node, {}}};
    slot.arrivals[0].station.allowed_robot_ids = {"R2"};
    slot.arrivals.push_back({"N2", {}});
    slot.arrivals.back().station.allowed_robot_ids = {"R1"};
    auto& request = data.request(1);
    request.robot.capabilities.actions = slot.required_actions;
    request.permitted.push_back({"S1", "N2"});
    request.permitted.push_back({"S1", "N2"});
    CHECK(data.solve().estimates_needed == std::vector{data.candidate(1, 1, 1)});
    data.route(1, 1, 12s, 4, 1);
    CHECK(allocations(data.solve()) == std::vector{data.candidate(1, 1, 1)});
}

TEST_CASE("Control supplies charge order without sending battery percentages", "[slots]") {
    SlotCase data(2, 1, MissionType::Charging);
    data.request(1).charging_rank = 2;
    data.request(2).charging_rank = 1;
    CHECK(data.solve().estimates_needed == std::vector{data.candidate(2, 1), data.candidate(1, 1)});
    data.route(1, 1, 1s);
    data.route(2, 1, 90s);
    const auto ranked = data.solve();
    CHECK(allocations(ranked) == std::vector{data.candidate(2, 1)});
    expect_slot_wait(ranked, "Q1", WaitReason::HigherPriority);
    data.request(1).charging_rank = 1;
    CHECK(allocations(data.solve()) == std::vector{data.candidate(1, 1)});
}

TEST_CASE("Two charging places are allocated jointly without blocking a restricted robot", "[slots]") {
    SlotCase data(3, 2, MissionType::Charging);
    data.request(1).charging_rank = 0;
    data.request(2).charging_rank = 1;
    data.request(3).charging_rank = 2;
    data.request(2).permitted = {{"S1", "N1"}};
    data.route(1, 1, 1s);
    data.route(1, 2, 30s);
    data.route(2, 1, 5s);
    data.route(3, 1, 1s);
    data.route(3, 2, 1s);
    const auto result = data.solve();
    CHECK(allocations(result) == std::vector{data.candidate(1, 2), data.candidate(2, 1)});
    expect_slot_wait(result, "Q3", WaitReason::HigherPriority);
}

TEST_CASE("A blocked charge trip does not claim another robot's only free place", "[slots]") {
    SlotCase data(2, 1, MissionType::Charging);
    data.request(2).charging_rank = 1;
    data.route(1, 1, 0ms).value = EstimateIssue::TemporarilyBlocked;
    data.route(2, 1, 5s);
    const auto result = data.solve();
    CHECK(allocations(result) == std::vector{data.candidate(2, 1)});
    expect_slot_wait(result, "Q1", WaitReason::TemporarilyBlocked);
}

TEST_CASE("Equal service choices do not depend on order or request names", "[slots]") {
    SlotCase data(2, 2);
    data.request(1).request_id = "Z";
    for (int r : {1, 2})
        for (int s : {1, 2}) data.route(r, s, 5s, 2);
    const std::vector expected{data.candidate(2, 2), data.candidate(1, 1)};
    CHECK(allocations(data.solve()) == expected);
    std::ranges::reverse(data.snapshot.requests);
    std::ranges::reverse(data.snapshot.slots);
    std::ranges::reverse(data.estimates);
    for (auto& job : data.snapshot.requests) std::ranges::reverse(job.permitted);
    CHECK(allocations(data.solve()) == expected);
}

TEST_CASE("Chargers and parking use separate permissions within one cycle", "[slots]") {
    SlotCase data(2, 2);
    data.request(2).type = MissionType::Charging;
    data.request(2).robot.allowed_mission_types = {MissionType::Charging};
    data.slot(2).type = MissionType::Charging;
    data.route(1, 1, 0ms).value = ApproachLowerBound{2s};
    data.route(2, 2, 0ms).value = ApproachLowerBound{6s};
    const auto request = data.solve();
    CHECK(request.estimate_request == EstimateRequest::WithTraffic);
    CHECK(request.estimates_needed == std::vector{data.candidate(2, 2), data.candidate(1, 1)});
    CHECK(request.assignments.empty());
    data.estimates[0].value = ApproachCost{3s, 2};
    const auto partial = data.solve().finish_at_time_limit();
    CHECK(partial.status == AssignmentStatus::Partial);
    CHECK(allocations(partial) == std::vector{data.candidate(1, 1)});
    expect_slot_wait(partial, "Q2", WaitReason::TimeLimit);
}

TEST_CASE("Two competing robots can exchange their provisional places after refinement", "[slots]") {
    SlotCase data(2, 2);
    for (int r : {1, 2})
        for (int s : {1, 2})
            data.route(r, s, 0ms).value = ApproachLowerBound{r == s ? 1s : 3s};
    const auto first = data.solve();
    CHECK(first.estimates_needed == std::vector{data.candidate(1, 1), data.candidate(2, 2)});
    data.estimates[0].value = ApproachCost{9s, 2};
    data.estimates[3].value = ApproachCost{1s, 1};
    const auto second = data.solve();
    CHECK(second.estimates_needed == std::vector{data.candidate(1, 2), data.candidate(2, 1)});
    CHECK(second.assignments.empty());
    data.estimates[1].value = ApproachCost{3s, 2};
    data.estimates[2].value = ApproachCost{3s, 2};
    CHECK(allocations(data.solve()) == std::vector{data.candidate(1, 2), data.candidate(2, 1)});
}

TEST_CASE("Unresolved competition for one place blocks only the related requests", "[slots]") {
    SlotCase data(3, 2, MissionType::Charging);
    data.request(1).permitted = {{"S1", "N1"}};
    data.request(2).permitted = {{"S1", "N1"}};
    data.request(2).charging_rank = 1;
    data.request(3).permitted = {{"S2", "N2"}};
    data.route(2, 1, 1s);
    data.route(3, 2, 3s);
    SECTION("initial estimate missing") {}
    SECTION("traffic search incomplete") { data.route(1, 1, 0ms).value = EstimateIssue::SearchLimit; }
    SECTION("unverified preferred robot") { data.route(1, 1, 0ms).value = ApproachLowerBound{5s}; }
    const auto partial = data.solve().finish_at_time_limit();
    CHECK(allocations(partial) == std::vector{data.candidate(3, 2)});
    expect_slot_wait(partial, "Q1", WaitReason::TimeLimit);
    expect_slot_wait(partial, "Q2", WaitReason::TimeLimit);
}

TEST_CASE("Two places sharing an arrival cannot be split on timeout", "[slots]") {
    SlotCase data(2, 2);
    data.slot(2).arrivals[0].node_id = "N1";
    data.request(1).permitted = {{"S1", "N1"}};
    data.request(2).permitted = {{"S2", "N1"}};
    data.route(1, 1, 1s);
    const auto result = data.solve().finish_at_time_limit();
    CHECK(result.status == AssignmentStatus::Partial);
    CHECK(result.assignments.empty());
}

TEST_CASE("One robot cannot enter two service queues in a single snapshot", "[slots]") {
    SlotCase data(2, 2);
    data.request(2).robot.robot_id = data.request(1).robot.robot_id;
    data.request(2).type = MissionType::Charging;
    data.expect_error(PlanningError::DuplicateRobotId);
}

TEST_CASE("Malformed service data fails as a whole", "[slots]") {
    SlotCase data(2, 2);
    SECTION("missing map") { data.snapshot.id.map_id.clear(); data.expect_error(PlanningError::MissingMapId); }
    SECTION("duplicate request") {
        data.request(2).request_id = "Q1";
        data.expect_error(PlanningError::DuplicateMissionId);
    }
    SECTION("physical ID reused for parking and charging") {
        data.slot(2).type = MissionType::Charging;
        data.slot(2).slot_id = "S1";
        data.expect_error(PlanningError::DuplicateSlotId);
    }
    SECTION("wrong service") { data.request(1).type = MissionType::Work; data.expect_error(PlanningError::InvalidSlotType); }
    SECTION("clearance is a separate task") {
        data.slot(1).type = MissionType::ClearPath;
        data.expect_error(PlanningError::InvalidSlotType);
    }
    SECTION("unknown slot") {
        data.request(1).permitted.push_back({"lost", "N1"});
        data.expect_error(PlanningError::InvalidSlotAccess);
    }
    SECTION("arrival at a different slot") {
        data.request(1).permitted.push_back({"S1", "N2"});
        data.expect_error(PlanningError::InvalidSlotAccess);
    }
    SECTION("duplicate arrival") {
        data.slot(1).arrivals.push_back({"N1", {}});
        data.expect_error(PlanningError::InvalidTarget);
    }
    SECTION("empty slot ID") { data.slot(1).slot_id.clear(); data.expect_error(PlanningError::InvalidTarget); }
}

TEST_CASE("A route estimate must identify one request, its designated robot and a known arrival", "[slots]") {
    SlotCase data(2, 2);
    auto& route = data.route(1, 1, 1s);
    SECTION("stale revision") { ++data.snapshot.id.sequence; data.expect_error(PlanningError::SnapshotMismatch); }
    SECTION("another robot") { route.candidate.robot_id = "R2"; data.expect_error(PlanningError::UnknownCandidate); }
    SECTION("another arrival") { route.candidate.arrival_node_id = "N2"; data.expect_error(PlanningError::UnknownCandidate); }
    SECTION("invalid distance") {
        route.value = ApproachCost{1s, std::numeric_limits<double>::quiet_NaN()};
        data.expect_error(PlanningError::InvalidEstimate);
    }
    SECTION("duplicate estimate") {
        data.route(1, 1, 2s);
        data.expect_error(PlanningError::DuplicateEstimate);
    }
}

} // namespace
