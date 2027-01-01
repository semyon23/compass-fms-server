#include "../support/AdmissionFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <optional>
#include <vector>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

PlanningRequest input(const SippFixture& fleet, std::optional<AdmissionOptions> admission = AdmissionOptions{}) {
    return {fleet.environment, fleet.snapshot, fleet.state, {}, GroupSearchOptions{256}, admission};
}

SippFixture two_roads() {
    SippFixture fleet({.nodes = {{"A", {-3, 0}}, {"B", {3, 0}}, {"S", {0, -3}}, {"N", {0, 3}},
                                {"D", {-3, 10}}, {"F", {3, 10}}},
                       .edges = {{"ab", "A", "B"}, {"sn", "S", "N"}, {"df", "D", "F"}}});
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.set_path("R3", "D", {"df"}, 0);
    request_move(fleet, "R1", "B");
    request_move(fleet, "R3", "F");
    return fleet;
}

void only_third(const DecisionValidation& review) {
    REQUIRE(review.grants.size() == 1);
    CHECK(review.grants.front().robot_id == "R3");
    CHECK(review.grants.front().decision == Decision::Extend);
    CHECK(review.deferred.contains("R1"));
    CHECK_FALSE(review.deferred.contains("R3"));
}

TEST_CASE("A stopped crossing participant invalidates the dependent extension only", "[validation]") {
    auto fleet = two_roads();
    fleet.set_path("R2", "S", {"sn"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    request_move(fleet, "R2", "N");
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    REQUIRE(batch->dependencies().at("R1").contains("R2"));
    CHECK_FALSE(batch->dependencies().at("R3").contains("R2"));
    auto& report = *fleet.snapshot.executions.back().observation;
    ++fleet.snapshot.id.sequence;
    ++report.sequence;
    report.status = MotionStatus::Interrupted;
    const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
    only_third(checked);
    CHECK(checked.deferred.at("R1") == DecisionIssue::ChangedDependency);
    CHECK(checked.source == batch->result().source);
    CHECK(checked.checked_on == fleet.snapshot.id);
    CHECK(fleet.execution().base_end == 0);
    CHECK(fleet.state == PlanningState{});
}

TEST_CASE("A new robot can occupy a free node or reserve an intersecting edge", "[validation]") {
    auto fleet = two_roads();
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    REQUIRE_FALSE(batch->dependencies().at("R1").contains("R4"));
    ++fleet.snapshot.id.sequence;
    SECTION("confirmed stop at the destination") {
        fleet.add_idle("R4", "B", {3, 0});
    }
    SECTION("crossing without a shared node and without a command receipt") {
        fleet.set_path("R4", "S", {"sn"}, 0);
        fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
        fleet.snapshot.executions.back().pending_extension = PendingExtension{"sent", 1};
    }
    SECTION("confirmed crossing base") {
        fleet.set_path("R4", "S", {"sn"}, 1);
        fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    }
    const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
    only_third(checked);
    CHECK(checked.deferred.at("R1") == DecisionIssue::NewConflict);
    CHECK_FALSE(batch->result().reservations.robots.contains("R4"));
    REQUIRE(checked.checked_result);
    CHECK(checked.checked_result->source == fleet.snapshot.id);
    CHECK(checked.checked_result->reservations.robots.contains("R4"));
    CHECK(checked.checked_result->plans == checked.grants);
    CHECK(checked.checked_result->proposals.empty());
    CHECK(checked.checked_result->flow.memory == fleet.state.flow);
}

TEST_CASE("The new footprint and minimum gap matter even when the node ids differ", "[validation]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {4, 0.9}}, {"D", {8, 0.9}}},
                       .edges = {{"ab", "A", "B"}, {"cd", "C", "D"}}});
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.snapshot.minimum_robot_gap_m = 0.25;
    request_move(fleet, "R1", "B");
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    REQUIRE(batch->dependencies().contains("R1"));
    ++fleet.snapshot.id.sequence;
    fleet.add_idle("R4", "C", {4, 0.9});
    SECTION("space for both empty bodies") {
        CHECK(fleet.planner.validate_decision(*batch, input(fleet)).value().grants.size() == 1);
    }
    SECTION("load protrudes into the required gap") {
        fleet.snapshot.robots.back().geometry = loaded_robot();
        const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
        CHECK(checked.grants.empty());
        CHECK(checked.deferred.at("R1") == DecisionIssue::NewConflict);
    }
}

TEST_CASE("A repeated reading keeps the complete compatible packet and does not issue it", "[validation]") {
    auto fleet = two_roads();
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    ++fleet.snapshot.id.sequence;
    fleet.advance(20ms);
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.executions);
    std::ranges::reverse(fleet.snapshot.movements);
    const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
    REQUIRE(checked.grants.size() == 2);
    CHECK(checked.deferred.empty());
    std::vector<SpaceRequest> rights;
    for (const auto& plan : checked.grants) {
        REQUIRE_FALSE(plan.required.empty());
        for (const auto& space : plan.required) rights.push_back({plan.robot_id, space});
    }
    CHECK_FALSE(batch->result().reservations.check_batch(rights));
    CHECK(fleet.state == PlanningState{});
}

TEST_CASE("A change of order, access or requested boundary affects only its own road", "[validation]") {
    auto fleet = two_roads();
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    ++fleet.snapshot.id.sequence;
    SECTION("access revoked then restored") { ++fleet.robot().revision; }
    SECTION("another request for the same target") { fleet.snapshot.movements.front().request_id = "other"; }
    SECTION("confirmed prefix was extended") { fleet.execution().base_end = 1; }
    SECTION("new request to extend") {
        ++fleet.sample().sequence;
        fleet.sample().extension_requested = true;
    }
    SECTION("pending command") { fleet.execution().pending_extension = PendingExtension{"new", 1}; }
    const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
    only_third(checked);
    CHECK(checked.deferred.at("R1") == DecisionIssue::ChangedParticipant);
}

TEST_CASE("A parked start and a PBS detour retain the original command exactly", "[validation]") {
    SECTION("start") {
        SippFixture fleet;
        start_from_rest(fleet, "D");
        const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
        ++fleet.snapshot.id.sequence;
        ++fleet.robot().stationary->sequence;
        const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
        REQUIRE(checked.grants.size() == 1);
        CHECK(checked.grants.front().decision == Decision::Start);
        CHECK(checked.grants == batch->result().plans);
    }
    SECTION("detour") {
        SippFixture fleet(detour());
        fleet.set_path("R1", "A", {"ab", "bd"}, 0);
        fleet.context().first_blocked_edge = 0;
        request_move(fleet, "R1", "D");
        const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
        ++fleet.snapshot.id.sequence;
        const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
        REQUIRE(checked.grants.size() == 1);
        CHECK(checked.grants.front().decision == Decision::Reroute);
        CHECK(checked.grants.front().edges == std::vector<std::string>{"ac", "cd"});
    }
}

TEST_CASE("Rechecking a forecast cannot turn it into a start or extension", "[validation]") {
    auto fleet = two_roads();
    const auto batch = fleet.planner.plan_decisions(input(fleet, std::nullopt)).value();
    ++fleet.snapshot.id.sequence;
    fleet.add_idle("R4", "B", {3, 0});
    const auto checked = fleet.planner.validate_decision(*batch, input(fleet, std::nullopt)).value();
    REQUIRE(checked.schedules.size() == 1);
    CHECK(checked.schedules.front().routes.contains("R3"));
    CHECK(checked.deferred.contains("R1"));
    CHECK(checked.grants.empty());
    CHECK_FALSE(fleet.planner.validate_decision(*batch, input(fleet)));
}

TEST_CASE("A plan cannot outlive its evidence or its arrival window", "[validation]") {
    SippFixture fleet(straight());
    request_move(fleet, "R1", "B", 4s);
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    REQUIRE(batch->dependencies().contains("R1"));
    ++fleet.snapshot.id.sequence;
    SECTION("unchanged absolute deadline") { fleet.advance(1ms); }
    SECTION("rolling window with expired original evidence") {
        fleet.advance(501ms);
        fleet.snapshot.movements.front().timing->latest_arrival += 501ms;
    }
    const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
    CHECK(checked.grants.empty());
    CHECK(checked.deferred.at("R1") == DecisionIssue::Expired);
}

TEST_CASE("A known outage protects the crossing without freezing a separate road", "[validation][reconnect]") {
    auto fleet = two_roads();
    fleet.snapshot.movements.clear();
    fleet.set_path("R2", "S", {"sn"}, 1);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    fleet.accept();
    fleet.state = fleet.planner.interrupt(fleet.state, {fleet.snapshot.id, fleet.snapshot.now, "R2"}).value();
    ++fleet.snapshot.id.sequence;
    fleet.snapshot.executions.pop_back();
    fleet.snapshot.robots.pop_back();
    request_move(fleet, "R1", "B");
    request_move(fleet, "R3", "F");
    const auto& held = fleet.state.reservations.robots.at("R2");
    REQUIRE_FALSE(held.unbounded);
    REQUIRE_FALSE(held.committed.empty());
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    ++fleet.snapshot.id.sequence;
    SECTION("same outage and unchanged protected route") {
        const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
        REQUIRE(checked.grants.size() == 1);
        CHECK(checked.grants.front().robot_id == "R3");
        REQUIRE(checked.checked_result);
        CHECK(checked.checked_result->reservations.robots.at("R2") == held);
    }
    SECTION("unexplained absence") {
        fleet.state.connection_losses.clear();
        const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
        CHECK(checked.grants.empty());
        CHECK(checked.deferred.at("R3") == DecisionIssue::Incomplete);
    }
    SECTION("a different outage needs a new review") {
        ++fleet.state.connection_losses.at("R2").snapshot;
        const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
        CHECK(checked.grants.empty());
        CHECK(checked.deferred.at("R3") == DecisionIssue::Incomplete);
    }
    SECTION("protection was reduced during review") {
        fleet.state.reservations.robots.at("R2").committed.clear();
        const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
        CHECK(checked.grants.empty());
        CHECK(checked.deferred.at("R3") == DecisionIssue::Incomplete);
    }
}

TEST_CASE("Missing bounds prevent proving that the rest of the map is independent", "[validation]") {
    auto fleet = two_roads();
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    ++fleet.snapshot.id.sequence;
    SECTION("new robot with unknown position") {
        fleet.add_idle("R4", "B", {3, 0});
        fleet.snapshot.robots.back().stationary.reset();
    }
    SECTION("missing old participant") {
        fleet.snapshot.executions.pop_back();
        fleet.snapshot.robots.pop_back();
        fleet.snapshot.movements.pop_back();
    }
    const auto checked = fleet.planner.validate_decision(*batch, input(fleet)).value();
    CHECK(checked.grants.empty());
    CHECK(checked.deferred.at("R1") == DecisionIssue::Incomplete);
    CHECK(checked.deferred.at("R3") == DecisionIssue::Incomplete);
}

TEST_CASE("A batch is tied to its environment, policy and prior planning state", "[validation]") {
    auto fleet = two_roads();
    const auto batch = fleet.planner.plan_decisions(input(fleet)).value();
    auto current = input(fleet);
    SECTION("map revision") { ++fleet.snapshot.id.environment.revision; }
    SECTION("earlier snapshot") { --fleet.snapshot.id.sequence; }
    SECTION("new planning state") { fleet.state.last_applied = fleet.snapshot.id; }
    SECTION("changed direction") { fleet.state.flow.next_direction[0] = true; }
    SECTION("changed passage queue") { fleet.state.queue[{"M", {"R1", 1, false, "B"}}] = {}; }
    SECTION("different clearance") { fleet.snapshot.minimum_robot_gap_m = 0.3; }
    SECTION("changed group budget") { current.group_search->max_branches = 1; }
    SECTION("changed command size") { current.admission->max_new_edges = 1; }
    SECTION("removed timing") { fleet.snapshot.movements.front().timing.reset(); }
    CHECK_FALSE(fleet.planner.validate_decision(*batch, current));
}

} // namespace
} // namespace traffic_planning_core::test
