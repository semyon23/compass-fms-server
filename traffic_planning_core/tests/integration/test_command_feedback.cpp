#include "../support/CycleFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using enum CommandOutcome;
using namespace std::chrono_literals;

TEST_CASE("Only the accepted part becomes base and acceptance is not progress", "[cycle]") {
    ReservationFixture fleet;
    const auto plan = select_base(fleet, {1});
    REQUIRE(plan.plans.at(0).base_end == 2);
    complete(fleet, plan, Accepted);
    const auto& records = fleet.state.reservations.robots.at("R1");
    CHECK(records.route->base_end == 2);
    CHECK(records.route->edges == std::vector<std::string>{"ab", "bc"});
    CHECK_FALSE(records.route->pending);
    CHECK(records.planned.empty());
    CHECK(records.occupancy == plan.reservations.robots.at("R1").occupancy);
    CHECK(fleet.state.observations.at("R1").visit == 0);
    CHECK(fleet.state.reservations.blocker("R2", location(5))->protection == Protection::Committed);
    CHECK(fleet.state.reservations.blocker("R2", location(8))->protection == Protection::Committed);
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(12)));
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    fleet.execution().base_end = 2;
    CHECK(choice(fleet).previous_end == 2);
}

TEST_CASE("Unsent and definitively rejected commands leave all original rights intact", "[cycle]") {
    ReservationFixture fleet;
    const auto result = select_base(fleet);
    auto outcome = NotIssued;
    SECTION("not sent") {}
    SECTION("confirmed refusal") { outcome = Rejected; }
    complete(fleet, result, outcome);
    const auto& records = fleet.state.reservations.robots.at("R1");
    CHECK(records.route->base_end == 1);
    CHECK(records.committed == result.reservations.robots.at("R1").committed);
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(8)));
    CHECK(fleet.state.commands.empty() == (outcome == NotIssued));
    CHECK(choice(fleet).base_end == 3);
}

TEST_CASE("A reservation before send and a lost acknowledgement protect the same prefix", "[cycle]") {
    ReservationFixture fleet;
    auto outcome = Installed;
    SECTION("installed") {}
    SECTION("unknown") { outcome = Unknown; }
    const auto result = select_base(fleet, {1});
    complete(fleet, result, outcome);
    const auto& records = fleet.state.reservations.robots.at("R1");
    CHECK(records.route->base_end == 1);
    CHECK(records.route->pending == PendingExtension{"cmd", 2});
    CHECK(records.route->edges.size() == 2);
    CHECK(fleet.state.reservations.blocker("R2", location(5))->protection == Protection::Committed);
    CHECK(fleet.state.reservations.blocker("R2", location(8))->protection == Protection::Pending);
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(12)));
    CHECK(choice(fleet).required.empty());
    fleet.snapshot.now += 1h;
    fleet.execution().observation.reset();
    fleet.accept();
    CHECK(fleet.state.reservations.blocker("R2", location(8))->protection == Protection::Pending);
}

TEST_CASE("Late confirmation changes protection without implying physical clearance", "[cycle]") {
    ReservationFixture fleet;
    complete(fleet, select_base(fleet), Unknown);
    fleet.execution().base_end = 3;
    fleet.sample().connected = false;
    fleet.accept();
    const auto& table = fleet.state.reservations;
    CHECK_FALSE(table.robots.at("R1").route->pending);
    CHECK(table.blocker("R2", location(0)));
    CHECK(table.blocker("R2", location(5)));
    CHECK(table.blocker("R2", location(12))->protection == Protection::Committed);
    fleet.sample().connected = true;
    fleet.at_node(3);
    fleet.advance(6s);
    const auto loss = fleet.state.connection_losses.at("R1");
    fleet.snapshot.reconnections["R1"] = {loss.snapshot, fleet.sample().sequence};
    fleet.accept();
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(5)));
    CHECK(fleet.state.reservations.blocker("R2", location(12))->protection == Protection::Occupied);
}

TEST_CASE("Only a matching refusal clears the pending suffix and retry needs a fresh ID", "[cycle]") {
    ReservationFixture fleet;
    complete(fleet, select_base(fleet), Unknown);
    fleet.execution().rejected_extension_id = "old";
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    fleet.execution().rejected_extension_id = "cmd";
    fleet.accept();
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(12)));
    CHECK(fleet.state.reservations.blocker("R2", location(5)));
    fleet.execution().rejected_extension_id.reset();
    const auto retry = select_base(fleet);
    auto feedback = responses(retry);
    CHECK(apply_to(fleet, retry, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
    feedback.commands->at("R1").command_id = "retry";
    CHECK(apply_to(fleet, retry, feedback)->reservations.robots.at("R1").route->base_end == 3);
}

TEST_CASE("A closed-loop reroute installs only the selected branch", "[cycle]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.context().first_blocked_edge = 0;
    request_move(fleet, "R1", "D");
    const auto result = select_base(fleet);
    REQUIRE(result.plans.front().decision == Decision::Reroute);
    auto feedback = responses(result);
    ++feedback.commands->at("R1").execution->revision;
    complete(fleet, result, feedback);
    const auto& route = *fleet.state.reservations.robots.at("R1").route;
    CHECK(route.execution.revision == fleet.execution().id.revision + 1);
    CHECK(route.edges == std::vector<std::string>{"ac", "cd"});
    fleet.snapshot.movements.clear();
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    fleet.execution().edges = route.edges;
    fleet.execution().base_end = route.base_end;
    fleet.sample().execution = fleet.execution().id = route.execution;
    fleet.context().first_blocked_edge.reset();
    ++fleet.sample().sequence;
    CHECK(choice(fleet).decision == Decision::Keep);
}

TEST_CASE("A dispatch from rest needs a real execution ID and preserves the parked footprint", "[cycle]") {
    SippFixture fleet;
    auto path = fleet.execution();
    start_from_rest(fleet, "D");
    const auto result = select_base(fleet);
    auto feedback = responses(result, Unknown);
    CHECK(apply_to(fleet, result, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
    feedback.commands->at("R1").execution = path.id;
    complete(fleet, result, feedback);
    const auto& records = fleet.state.reservations.robots.at("R1");
    CHECK(records.route->execution == path.id);
    CHECK(records.route->pending == PendingExtension{"cmd", 3});
    CHECK(records.occupancy->stationary);
    CHECK(fleet.state.observations.empty());
    CHECK(fleet.plan() == std::unexpected(PlanningError::RoutingUnavailable));
    fleet.snapshot.movements.clear();
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    fleet.robot().stationary.reset();
    path.base_end = 3;
    fleet.snapshot.executions.push_back(path);
    fleet.accept();
    CHECK_FALSE(fleet.records().route->pending);
    CHECK(fleet.records().route->base_end == 3);
}

TEST_CASE("A command must match the proposal and its exact execution", "[cycle]") {
    MotionFixture fleet;
    auto result = select_base(fleet);
    auto feedback = responses(result);
    auto& receipt = feedback.commands->at("R1");
    SECTION("missing report") { feedback.commands->clear(); }
    SECTION("extra robot") { feedback.commands->emplace("R2", receipt); }
    SECTION("unrelated request") { receipt.request_id = "other"; }
    SECTION("empty ID") { receipt.command_id.clear(); }
    SECTION("wrong robot") { receipt.execution->robot_id = "R2"; }
    SECTION("different order") { receipt.execution->order_id = "other"; }
    SECTION("different step") { receipt.execution->step_id = "other"; }
    SECTION("old revision") { --receipt.execution->revision; }
    SECTION("other environment") { ++receipt.execution->environment.revision; }
    SECTION("different branch") { receipt.issued_edges[1] = "bd"; }
    SECTION("shortened") { receipt.issued_edges.pop_back(); }
    SECTION("no command falsely carries an ID") { receipt.outcome = NotIssued; }
    SECTION("unknown status") { receipt.outcome = static_cast<CommandOutcome>(99); }
    SECTION("missing resource") { result.plans.front().required.pop_back(); }
    SECTION("missing speed limit") { result.plans.front().speed_limits_mps.clear(); }
    SECTION("duplicated decision") { result.plans.push_back(result.plans.front()); }
    CHECK(apply_to(fleet, result, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
    CHECK(fleet.state == PlanningState{});
}

TEST_CASE("Replaying a whole batch is idempotent while a contradictory receipt is rejected", "[cycle]") {
    MotionFixture fleet;
    const auto result = select_base(fleet);
    auto feedback = responses(result, Unknown);
    complete(fleet, result, feedback);
    CHECK(apply_to(fleet, result, feedback) == fleet.state);
    feedback.commands->at("R1").outcome = Rejected;
    CHECK(apply_to(fleet, result, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
    CHECK(fleet.state.reservations.robots.at("R1").route->pending);
}

TEST_CASE("Discarding a batch with proposals applies no motion, schedule or wait", "[cycle]") {
    MotionFixture fleet;
    const auto result = select_base(fleet);
    auto feedback = responses(result, NotIssued);
    feedback.status = ApplicationStatus::Discarded;
    CHECK(apply_to(fleet, result, feedback) == fleet.state);
}

TEST_CASE("A discarded cycle cannot silently contain an installed command", "[cycle]") {
    MotionFixture fleet;
    const auto result = select_base(fleet);
    auto feedback = responses(result, Unknown);
    feedback.status = ApplicationStatus::Discarded;
    CHECK(apply_to(fleet, result, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
}

} // namespace
} // namespace traffic_planning_core::test
