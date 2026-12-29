#include "../support/DeadlockFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("Two occupied endpoints cannot be exchanged by changing mission priority", "[deadlock]") {
    auto fleet = exchange();
    fleet.snapshot.movements[0].priority = MissionPriority::Critical;
    const auto plan = coordinate(fleet).value();
    REQUIRE(plan.waiting.dependencies.size() == 2);
    CHECK(plan.waiting.dependencies[0].waiting == Passage{"R1", 1, true, "ab"});
    CHECK(plan.waiting.dependencies[0].owner == "R2");
    CHECK(plan.waiting.dependencies[0].reason == WaitReason::Occupied);
    REQUIRE(plan.waiting.cycles.size() == 1);
    const auto& cycle = plan.waiting.cycles.front();
    CHECK(cycle.members == std::vector<std::string>{"R1", "R2"});
    CHECK(cycle.action == CycleAction::NeedsControl);
    CHECK_FALSE(cycle.robot_id);
    CHECK(cycle.edges.empty());
    CHECK(plan.plans.empty());
    CHECK(plan.proposals[0].routes.empty());
    CHECK(plan.flow.limits.at("R1").through == 0);
    CHECK(plan.flow.limits.at("R2").through == 0);
}

TEST_CASE("A pocket yields a single checked first move without granting a swap", "[deadlock]") {
    const auto fleet = exchange(with_pocket());
    const auto plan = coordinate(fleet).value();
    REQUIRE(plan.waiting.cycles.size() == 1);
    const auto& cycle = plan.waiting.cycles.front();
    CHECK(cycle.action == CycleAction::Yield);
    CHECK(cycle.robot_id == "R1");
    CHECK(cycle.edges == std::vector<std::string>{"ap"});
    CHECK(plan.plans.empty());
    CHECK(plan.flow.limits.at("R2").through == 0);
    CHECK(plan.reservations.robots.at("R1").route->edges.empty());
    CHECK(fleet.snapshot.executions[0].edges == std::vector<std::string>{"ab"});
    CHECK(plan.reservations.blocker("R2", plan.waiting.dependencies[1].required)->owner == "R1");
    CHECK(fleet.state == PlanningState{});
}

TEST_CASE("An occupied pocket cannot be freed by a speculative command", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.add_idle("R3", "P", {0, 3});
    CHECK(cycle_of(fleet).action == CycleAction::NeedsControl);
}

TEST_CASE("A short pocket does not clear the waiting vehicle's swept area", "[deadlock]") {
    auto map = with_pocket();
    map.nodes.back().position = {0, 0.45};
    const auto fleet = exchange(map);
    CHECK(cycle_of(fleet).action == CycleAction::NeedsControl);
}

TEST_CASE("A one-way trap with no path back to the mission is not a pocket", "[deadlock]") {
    auto map = with_pocket();
    map.edges.pop_back();
    CHECK(cycle_of(exchange(map)).action == CycleAction::NeedsControl);
}

TEST_CASE("A no-stop area prevents a pocket manoeuvre", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.context().no_stop_areas.push_back(rectangle(-1, 2, 1, 4));
    CHECK(cycle_of(fleet).action == CycleAction::NeedsControl);
}

TEST_CASE("A protected exit is not available as a refuge", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.snapshot.required_exits.push_back({"R2", 5, location(0, 3).area});
    CHECK(cycle_of(fleet).action == CycleAction::NeedsControl);
}

TEST_CASE("A pocket may require a complete transition through a transit point", "[deadlock]") {
    auto map = exchange_map();
    map.nodes.push_back(transit("T", {0, 2}));
    map.nodes.push_back({"P", {0, 5}});
    map.edges.push_back({"at", "A", "T"});
    map.edges.push_back({"tp", "T", "P"});
    map.edges.push_back({"pt", "P", "T"});
    map.edges.push_back({"ta", "T", "A"});
    const auto cycle = cycle_of(exchange(map));
    REQUIRE(cycle.action == CycleAction::Yield);
    CHECK(cycle.edges == std::vector<std::string>{"at", "tp"});
}

TEST_CASE("The exit search crosses a forbidden stop and keeps the first legal pocket", "[deadlock]") {
    auto map = with_pocket();
    map.nodes.back().rules.stop = Permission::Forbidden;
    map.nodes.push_back({"Q", {0, 6}});
    map.edges.push_back({"pq", "P", "Q"});
    map.edges.push_back({"qp", "Q", "P"});
    const auto cycle = cycle_of(exchange(map));
    REQUIRE(cycle.action == CycleAction::Yield);
    CHECK(cycle.edges == std::vector<std::string>{"ap", "pq"});
}

TEST_CASE("An operation in the suffix cannot be dropped to escape", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.execution().operations.push_back({"collect", 1, 2s});
    CHECK(cycle_of(fleet).action == CycleAction::NeedsControl);
}

TEST_CASE("A zero search budget reports an incomplete search instead of physical impossibility", "[deadlock]") {
    const auto fleet = exchange(with_pocket());
    const auto cycle = cycle_of(fleet, 0);
    CHECK(cycle.action == CycleAction::SearchLimitReached);
    CHECK(cycle.attempts == 0);
    CHECK(cycle.edges.empty());
}

TEST_CASE("An exit must fit within the remaining time to the original goal", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.snapshot.movements[0].timing->latest_arrival = 7s;
    const auto cycle = cycle_of(fleet);
    CHECK(cycle.action == CycleAction::NeedsControl);
    CHECK(cycle.edges.empty());
}

TEST_CASE("An interrupted vehicle requires a fresh state before an exit search", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.sample().status = MotionStatus::Interrupted;
    const auto cycle = cycle_of(fleet);
    CHECK(cycle.action == CycleAction::AwaitConfirmation);
    CHECK(cycle.attempts == 0);
}

TEST_CASE("A route expansion limit also bounds recovery without a PBS job", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.snapshot.movements.clear();
    const auto plan = coordinate(fleet, 128, 1s, 0).value();
    CHECK(plan.waiting.cycles.at(0).action == CycleAction::SearchLimitReached);
    CHECK(plan.waiting.cycles.at(0).attempts == 0);
}

TEST_CASE("The branch budget includes unsuccessful manoeuvres", "[deadlock]") {
    const auto fleet = exchange(with_pocket());
    const auto cycle = cycle_of(fleet, 1);
    CHECK(cycle.action == CycleAction::SearchLimitReached);
    CHECK(cycle.attempts == 1);
    CHECK(cycle.edges.empty());
    CHECK(cycle_of(fleet, 2).action == CycleAction::Yield);
}

TEST_CASE("No route expansion budget cannot be bypassed through a pocket search", "[deadlock]") {
    const auto fleet = exchange(with_pocket());
    const auto plan = coordinate(fleet, 128, 1s, 0).value();
    CHECK(plan.waiting.cycles.at(0).action == CycleAction::SearchLimitReached);
    CHECK(plan.waiting.cycles.at(0).edges.empty());
}

TEST_CASE("A pending command in a cycle requires confirmation before a manoeuvre", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.execution().pending_extension = PendingExtension{"command", 1};
    const auto plan = coordinate(fleet).value();
    REQUIRE(plan.waiting.cycles.size() == 1);
    CHECK(plan.waiting.cycles[0].action == CycleAction::AwaitConfirmation);
    CHECK(plan.reservations.robots.at("R1").route->pending == fleet.execution().pending_extension);
    CHECK(plan.waiting.cycles[0].edges.empty());
}

TEST_CASE("Only one first move is proposed when both sides have a pocket", "[deadlock]") {
    auto map = with_pocket();
    map.nodes.push_back({"Q", {4, -3}});
    map.edges.push_back({"bq", "B", "Q"});
    map.edges.push_back({"qb", "Q", "B"});
    auto fleet = exchange(map);
    fleet.snapshot.movements.front().priority = MissionPriority::Critical;
    const auto cycle = cycle_of(fleet);
    CHECK(cycle.action == CycleAction::Yield);
    CHECK(cycle.robot_id == "R2");
    CHECK(cycle.edges == std::vector<std::string>{"bq"});
}

TEST_CASE("Another participant can yield if the first pocket is unsafe", "[deadlock]") {
    auto map = with_pocket();
    map.nodes.push_back({"Q", {4, -3}});
    map.edges.push_back({"bq", "B", "Q"});
    map.edges.push_back({"qb", "Q", "B"});
    auto fleet = exchange(map);
    fleet.add_idle("R3", "P", {0, 3});
    const auto cycle = cycle_of(fleet);
    CHECK(cycle.robot_id == "R2");
    CHECK(cycle.edges == std::vector<std::string>{"bq"});
}

TEST_CASE("A three-way ring cannot progress by assuming simultaneous departure", "[deadlock]") {
    const auto fleet = ring();
    const auto result = coordinate(fleet).value();
    REQUIRE(result.waiting.cycles.size() == 1);
    CHECK(result.waiting.cycles[0].members == std::vector<std::string>{"R1", "R2", "R3"});
    CHECK(result.waiting.cycles[0].action == CycleAction::NeedsControl);
    CHECK(result.waiting.dependencies.size() == 3);
    CHECK(result.plans.empty());
}

TEST_CASE("Feedback never installs a speculative escape or erases an occupied start", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    const auto plan = coordinate(fleet).value();
    const auto before = fleet.state;
    const auto discarded = fleet.planner.apply_feedback(fleet.state, plan, {plan.source, ApplicationStatus::Discarded});
    REQUIRE(discarded == before);
    fleet.state = fleet.planner.apply_feedback(fleet.state, plan, {plan.source, ApplicationStatus::Applied}).value();
    CHECK(fleet.state.reservations == plan.reservations);
    CHECK(fleet.state.reservations.robots.at("R1").route->edges.empty());
    ++fleet.snapshot.id.sequence;
    const auto again = coordinate(fleet).value();
    CHECK(again.waiting.cycles == plan.waiting.cycles);
    CHECK(again.waiting.dependencies == plan.waiting.dependencies);
}

TEST_CASE("Changing input order cannot change the exit choice or the wait graph", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    const auto original = coordinate(fleet).value().waiting;
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.executions);
    std::ranges::reverse(fleet.snapshot.movements);
    const auto other = coordinate(fleet).value().waiting;
    CHECK(original.dependencies == other.dependencies);
    CHECK(original.cycles == other.cycles);
}

} // namespace
} // namespace traffic_planning_core::test
