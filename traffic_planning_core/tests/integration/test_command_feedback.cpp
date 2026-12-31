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

TEST_CASE("One delayed receipt updates only its rights on the latest map", "[cycle]") {
    ReservationFixture fleet;
    const auto plan = select_base(fleet, {1});
    const auto batch = responses(plan, Installed);
    complete(fleet, plan, batch);
    CommandFeedback report{plan.source, batch.commands->at("R1")};
    report.receipt.outcome = Unknown;
    const auto installed = fleet.state;
    fleet.state = fleet.planner.apply_feedback(fleet.state, report).value();
    CHECK(fleet.state.reservations == installed.reservations);
    CHECK(fleet.planner.apply_feedback(fleet.state, report) == fleet.state);
    report.receipt.outcome = CancelledBeforeSend;
    CHECK(fleet.planner.apply_feedback(fleet.state, report) == std::unexpected(PlanningError::FeedbackMismatch));

    fleet.advance(fleet.snapshot.now + 100ms);
    fleet.accept();
    const auto newer = fleet.state;
    REQUIRE(newer.last_applied != plan.source);
    report.receipt.outcome = Accepted;
    const auto accepted = fleet.planner.apply_feedback(newer, report).value();
    CHECK(accepted.last_applied == newer.last_applied);
    CHECK(accepted.last_feedback == newer.last_feedback);
    CHECK(accepted.last_time == newer.last_time);
    CHECK(accepted.observations == newer.observations);
    CHECK(accepted.reservations.robots.at("R1").occupancy == newer.reservations.robots.at("R1").occupancy);
    CHECK(accepted.reservations.robots.at("R1").route->base_end == 2);
    CHECK_FALSE(accepted.reservations.robots.at("R1").route->pending);
    CHECK(accepted.reservations.blocker("R2", location(8))->protection == Protection::Committed);
    CHECK(fleet.planner.apply_feedback(accepted, report) == accepted);
    report.receipt.outcome = Rejected;
    CHECK(fleet.planner.apply_feedback(accepted, report) == std::unexpected(PlanningError::FeedbackMismatch));
}

TEST_CASE("Rejection restores the exact former route and drops only this suffix", "[cycle]") {
    ReservationFixture fleet;
    const auto plan = select_base(fleet);
    auto batch = responses(plan, Installed);
    ++batch.commands->at("R1").execution->revision;
    const auto& original = plan.reservations.robots.at("R1");
    complete(fleet, plan, batch);
    CommandFeedback report{plan.source, batch.commands->at("R1")};
    auto expected = original.route;
    SECTION("robot refused the update") {
        report.receipt.outcome = Rejected;
        expected->rejected_command = "cmd";
    }
    SECTION("cancelled before transmission") { report.receipt.outcome = CancelledBeforeSend; }
    const auto next = fleet.planner.apply_feedback(fleet.state, report).value();
    const auto& after = next.reservations.robots.at("R1");
    CHECK(after.route == expected);
    CHECK(after.committed == original.committed);
    CHECK(after.occupancy == original.occupancy);
    CHECK(next.commands.at("R1").ids.contains("cmd"));
    CHECK(next.reservations.blocker("R2", location(5)));
    CHECK_FALSE(next.reservations.blocker("R2", location(8)));
    CHECK(fleet.planner.apply_feedback(next, report) == next);
}

TEST_CASE("A late reply cannot stand in for another command or missing protection", "[cycle]") {
    ReservationFixture fleet;
    const auto plan = select_base(fleet);
    const auto batch = responses(plan, Installed);
    complete(fleet, plan, batch);
    CommandFeedback report{plan.source, batch.commands->at("R1")};
    report.receipt.outcome = Accepted;
    SECTION("other snapshot") { ++report.installed_on.sequence; }
    SECTION("other map version") { ++report.installed_on.environment.map_version; }
    SECTION("other command") { report.receipt.command_id = "earlier"; }
    SECTION("other mission") { report.receipt.request_id = "other"; }
    SECTION("other robot") { report.receipt.execution->robot_id = "R2"; }
    SECTION("other revision") { ++report.receipt.execution->revision; }
    SECTION("other edge") { report.receipt.issued_edges.back() = "different"; }
    SECTION("missing execution") { report.receipt.execution.reset(); }
    SECTION("not a final or unknown outcome") { report.receipt.outcome = NotIssued; }
    SECTION("right removed independently") { fleet.state.reservations.robots.at("R1").committed.pop_back(); }
    const auto before = fleet.state;
    CHECK(fleet.planner.apply_feedback(fleet.state, report) == std::unexpected(PlanningError::FeedbackMismatch));
    CHECK(fleet.state == before);
}

TEST_CASE("A late outcome invalidates only the owner and its direct base dependencies", "[cycle]") {
    ReservationFixture fleet;
    const auto result = select_base(fleet);
    const auto batch = responses(result, Installed);
    complete(fleet, result, batch);
    auto& watches = fleet.state.base_dependencies.emplace();
    watches.source = result.source;
    watches.holds["R1"] = {};
    watches.holds["R2"].obstacle = ReservationConflict{"R1"};
    watches.trial_holds["R3"].obstacle = ReservationConflict{"R1"};
    watches.holds["R4"].obstacle = ReservationConflict{"R5"};
    watches.recorded = watches.size();

    CommandFeedback reply{result.source, batch.commands->at("R1")};
    reply.receipt.outcome = Rejected;
    const auto after = fleet.planner.apply_feedback(fleet.state, reply).value();
    REQUIRE(after.base_dependencies);
    CHECK(after.base_dependencies->recorded == 1);
    CHECK(after.base_dependencies->size() == 1);
    CHECK(after.base_dependencies->holds.at("R4") == watches.holds.at("R4"));
}

TEST_CASE("A rejected reroute restores the route revision at the stitch", "[cycle]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.context().first_blocked_edge = 0;
    request_move(fleet, "R1", "D");
    const auto plan = select_base(fleet);
    REQUIRE(plan.plans.front().decision == Decision::Reroute);
    auto batch = responses(plan, Installed);
    ++batch.commands->at("R1").execution->revision;
    complete(fleet, plan, batch);
    CommandFeedback report{plan.source, batch.commands->at("R1")};
    report.receipt.outcome = Rejected;
    fleet.state = fleet.planner.apply_feedback(fleet.state, report).value();
    const auto& route = *fleet.state.reservations.robots.at("R1").route;
    CHECK(route.execution == fleet.execution().id);
    CHECK(route.edges.empty());
    CHECK_FALSE(route.pending);
    fleet.snapshot.movements.clear();
    CHECK(fleet.plan().has_value());
}

} // namespace
} // namespace traffic_planning_core::test
