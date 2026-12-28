#include "../support/PriorityFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture blocked_chain() {
    SippFixture fleet({.nodes = {{"A", {-4, 0}}, {"B", {0, 0}}, {"C", {0, 4}}, {"D", {6, 4}},
                                 {"F", {12, 4}}, {"S", {3, 1}}, {"N", {3, 7}},
                                 {"U", {9, -5}}, {"V", {9, 7}}, {"Q", {0.5, 4}}},
                       .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"},
                                 {"df", "D", "F"}, {"sn", "S", "N"}, {"uv", "U", "V"},
                                 {"cq", "C", "Q"}}});
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.set_path("R2", "B", {"bc"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    fleet.add_idle("R3", "C", {0, 4});
    request_move(fleet, "R1", "B");
    request_move(fleet, "R2", "C");
    fleet.snapshot.movements[0].priority = MissionPriority::Critical;
    fleet.snapshot.movements[1].priority = MissionPriority::Low;
    return fleet;
}

void assign_exit(SippFixture& fleet, std::string goal = "D") {
    request_move(fleet, "R3", std::move(goal));
    fleet.snapshot.movements.back().priority = MissionPriority::Low;
}

void add_competitor(SippFixture& fleet, bool downstream = false) {
    fleet.set_path("R4", downstream ? "U" : "S", {downstream ? "uv" : "sn"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    request_move(fleet, "R4", downstream ? "V" : "N");
    fleet.snapshot.movements.back().priority = MissionPriority::High;
}

TEST_CASE("A parked blocker yields an explicit ClearPath request without a parking assignment", "[clearance]") {
    SippFixture fleet(straight());
    fleet.add_idle("R2", "B", {4, 0});
    request_move(fleet, "R1", "B");
    const auto plan = compare_queue(fleet).value();
    const auto& group = plan.proposals.at(0);
    REQUIRE(group.clearances.size() == 1);
    const auto& request = group.clearances.front();
    CHECK(request.waiting == PassageKey{"move-R1", {"R1", 1, true, "ab"}});
    CHECK(request.blocker == "R2");
    CHECK(request.status == ClearanceStatus::NeedsGoal);
    CHECK(plan.reservations.blocker("R1", request.required)->owner == "R2");
    CHECK(group.failure == PlanningError::RouteBlocked);
    CHECK(group.routes.empty());
    CHECK(group.transfers.empty());
    CHECK(plan.plans.empty());
    CHECK(fleet.snapshot.movements.size() == 1);
}

TEST_CASE("An available bypass needs no request to move an idle neighbour", "[clearance]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.add_idle("R2", "B", {3, 0});
    request_move(fleet, "R1", "D");
    const auto group = crossing_order(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.clearances.empty());
    CHECK(group.routes.at("R1").route.edges == std::vector<std::string>{"ac", "cd"});
    CHECK_FALSE(group.routes.contains("R2"));
}

TEST_CASE("A missing location cannot justify moving a supposed obstacle", "[clearance]") {
    auto fleet = blocked_chain();
    fleet.snapshot.robots.back().stationary.reset();
    const auto group = crossing_order(fleet);
    CHECK(group.failure == PlanningError::InsufficientData);
    CHECK(group.clearances.empty());
    CHECK(group.transfers.empty());
    CHECK(group.routes.empty());
}

TEST_CASE("The last stationary robot in a blocked chain must receive a goal from Control", "[clearance]") {
    const auto fleet = blocked_chain();
    const auto group = crossing_order(fleet);
    REQUIRE(group.clearances.size() == 2);
    CHECK(group.clearances[1].blocker == "R3");
    CHECK(group.clearances[1].status == ClearanceStatus::NeedsGoal);
    CHECK(group.failure == PlanningError::RouteBlocked);
    CHECK(group.routes.empty());
    CHECK(group.transfers.empty());
}

TEST_CASE("Only the necessary manoeuvre inherits through two blocked missions", "[clearance][priority]") {
    auto fleet = blocked_chain();
    assign_exit(fleet);
    add_competitor(fleet);
    const auto result = compare_queue(fleet).value();
    REQUIRE(result.proposals.size() == 1);
    const auto& group = result.proposals.front();
    REQUIRE_FALSE(group.failure);
    REQUIRE(group.clearances.size() == 2);
    CHECK(group.clearances[0].status == ClearanceStatus::AwaitingExit);
    CHECK(group.clearances[1].status == ClearanceStatus::AwaitingExit);
    REQUIRE_FALSE(group.transfers.empty());
    CHECK(group.transfers[0].source.request_id == "move-R1");
    CHECK(group.transfers[0].through == Passage{"R3", 1, false, "D"});
    CHECK(group.transfers[0].priority == MissionPriority::Critical);
    CHECK(group.queue.at(0).first.passage.robot_id == "R3");
    CHECK(group.queue.at(0).reason == QueueReason::Inheritance);
    CHECK(group.routes.size() == 2);
    CHECK(group.routes.at("R3").loss == 0ms);
    CHECK(group.routes.at("R4").loss == 6s);
    CHECK_FALSE(group.routes.contains("R1"));
    CHECK_FALSE(group.routes.contains("R2"));
    CHECK(disjoint(group));
    CHECK(result.reservations.blocker("R2", group.clearances[1].required)->owner == "R3");
    CHECK(result.plans.empty());
    CHECK(fleet.snapshot.movements[1].priority == MissionPriority::Low);
    CHECK(fleet.snapshot.movements[2].priority == MissionPriority::Low);
}

TEST_CASE("Inherited urgency ends after the exit and cannot win a later intersection", "[clearance][priority]") {
    auto fleet = blocked_chain();
    assign_exit(fleet, "F");
    add_competitor(fleet, true);
    const auto group = crossing_order(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.transfers.at(0).through == Passage{"R3", 1, false, "D"});
    CHECK(group.queue.at(0).first.passage.robot_id == "R4");
    CHECK(group.queue.at(0).reason == QueueReason::Mission);
    CHECK(group.routes.at("R3").loss == 6s);
    CHECK(disjoint(group));
}

TEST_CASE("Clearing an obstruction never lowers the executor's own mission priority", "[clearance]") {
    auto fleet = blocked_chain();
    assign_exit(fleet);
    fleet.snapshot.movements[2].priority = MissionPriority::Critical;
    add_competitor(fleet);
    const auto group = crossing_order(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.transfers.empty());
    CHECK(group.queue.at(0).first.passage.robot_id == "R3");
    CHECK(group.queue.at(0).reason == QueueReason::Mission);
    CHECK(group.clearances.size() == 2);
}

TEST_CASE("A rejected exit cannot lend its priority to a later proposal", "[clearance][priority]") {
    auto fleet = blocked_chain();
    assign_exit(fleet);
    add_competitor(fleet);
    const auto result = compare_queue(fleet).value();
    REQUIRE_FALSE(result.proposals[0].transfers.empty());
    const ExecutionFeedback discarded{result.source, ApplicationStatus::Discarded};
    fleet.state = fleet.planner.apply_feedback(fleet.state, result, discarded).value();
    fleet.snapshot.movements.erase(fleet.snapshot.movements.begin(), fleet.snapshot.movements.begin() + 2);
    next_cycle(fleet);
    SECTION("the unrequested approach to C is still forecast") {
        const auto blocked = crossing_order(fleet);
        CHECK(blocked.failure);
        CHECK(blocked.routes.empty());
        CHECK(blocked.transfers.empty());
        return;
    }
    // Control также снял изменяемое продолжение B → C. Позиция R2 в B остаётся защищена.
    fleet.snapshot.executions[1].edges.clear();
    const auto group = crossing_order(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.transfers.empty());
    CHECK(group.queue.at(0).first.passage.robot_id == "R4");
    CHECK(fleet.state.queue.empty());
}

TEST_CASE("A goal that leaves the body in the exit yields no clearing route", "[clearance]") {
    auto fleet = blocked_chain();
    SECTION("stay at the same node") { assign_exit(fleet, "C"); }
    SECTION("the reference point moves but the body still blocks") { assign_exit(fleet, "Q"); }
    const auto group = crossing_order(fleet);
    CHECK(group.failure == PlanningError::RouteBlocked);
    CHECK(group.clearances.at(1).status == ClearanceStatus::NoExit);
    CHECK(group.transfers.empty());
    CHECK(group.routes.empty());
}

TEST_CASE("The next dependency receives priority only after confirmed physical clearance", "[clearance]") {
    auto fleet = blocked_chain();
    assign_exit(fleet);
    apply_cycle(fleet);
    const auto waiting = crossing_order(fleet);
    REQUIRE_FALSE(waiting.failure);
    CHECK_FALSE(waiting.routes.contains("R2"));
    auto& parked = fleet.snapshot.robots[2];
    parked.node_id = "D";
    parked.stationary->position = {6, 4};
    ++parked.stationary->sequence;
    parked.stationary->observed_at = fleet.snapshot.now;
    fleet.snapshot.movements.pop_back();
    const auto next = crossing_order(fleet);
    REQUIRE_FALSE(next.failure);
    REQUIRE(next.transfers.size() == 1);
    CHECK(next.transfers.front().through.robot_id == "R2");
    CHECK(next.transfers.front().priority == MissionPriority::Critical);
    CHECK(next.routes.contains("R2"));
    CHECK_FALSE(next.routes.contains("R1"));
    CHECK(next.clearances.size() == 1);
}

TEST_CASE("Priority does not permit two robots to swap their occupied positions", "[clearance]") {
    auto map = straight();
    map.edges.push_back({"ba", "B", "A"});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.set_path("R2", "B", {"ba"}, 0);
    request_move(fleet, "R1", "B");
    request_move(fleet, "R2", "A");
    fleet.snapshot.movements.front().priority = MissionPriority::Critical;
    const auto group = crossing_order(fleet);
    CHECK(group.failure == PlanningError::RouteBlocked);
    CHECK(group.routes.empty());
    CHECK(group.transfers.empty());
    CHECK(group.queue.empty());
}

} // namespace
} // namespace traffic_planning_core::test
