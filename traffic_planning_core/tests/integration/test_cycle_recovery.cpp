#include "../support/CycleFixture.hpp"
#include "../support/PriorityFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using enum CommandOutcome;
using namespace std::chrono_literals;

TEST_CASE("A fresh pose alone cannot settle a missing command journal", "[cycle][recovery]") {
    ReservationFixture fleet;
    fleet.snapshot.recovery["R1"] = Reconciliation::MissingHistory;
    const auto initial = select_base(fleet);
    CHECK(initial.unreconciled.contains("R1"));
    CHECK(initial.plans.front().required.empty());
    CHECK(initial.reservations.blocker("R2", location(70))->protection == Protection::Unknown);
    complete(fleet, initial, NotIssued);
    fleet.snapshot.recovery.clear();
    fleet.advance(4100ms);
    fleet.accept();
    CHECK(fleet.state.unreconciled.contains("R1"));
    CHECK(choice(fleet).required.empty());
    fleet.snapshot.recovery["R1"] = Reconciliation::Verified;
    const auto verified = select_base(fleet);
    CHECK(verified.unreconciled.empty());
    CHECK(verified.plans.front().decision == Decision::Extend);
    CHECK(fleet.state.unreconciled.contains("R1"));
    complete(fleet, verified, NotIssued);
    CHECK(fleet.state.unreconciled.empty());
}

TEST_CASE("A missing participant blocks extensions until the robot and its journal return", "[cycle][recovery]") {
    ReservationFixture fleet;
    fleet.snapshot.recovery["R2"] = Reconciliation::MissingHistory;
    fleet.accept();
    fleet.snapshot.recovery.clear();
    CHECK(fleet.records().route->base_end == 1);
    CHECK(choice(fleet).required.empty());
    fleet.snapshot.recovery["R2"] = Reconciliation::Verified;
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    fleet.add_idle("R2", "D", {12, 0});
    fleet.accept();
    CHECK(fleet.state.unreconciled.empty());
    CHECK(fleet.state.reservations.blocker("R1", location(12))->protection == Protection::Occupied);
    CHECK(choice(fleet).base_end == 2);
}

TEST_CASE("An untrusted execution cannot finish reconciliation", "[cycle][recovery]") {
    ReservationFixture fleet;
    fleet.snapshot.recovery["R1"] = Reconciliation::Verified;
    SECTION("offline") { fleet.sample().connected = false; }
    SECTION("missing pose") { fleet.execution().observation.reset(); }
    SECTION("old pose") { fleet.snapshot.now += 1s; }
    SECTION("wrong execution") { ++fleet.sample().execution.revision; }
    SECTION("unknown verification marker") { fleet.snapshot.recovery["R1"] = static_cast<Reconciliation>(99); }
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
}

TEST_CASE("Recovery cannot create an anonymous obstacle", "[cycle][recovery]") {
    MotionFixture fleet;
    fleet.snapshot.recovery[""] = Reconciliation::MissingHistory;
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnknownRobot));
}

TEST_CASE("Restart with a complete snapshot rebuilds a pending extension and its endpoint", "[cycle][recovery]") {
    ReservationFixture fleet;
    fleet.execution().pending_extension = PendingExtension{"recovered", 2};
    fleet.snapshot.recovery["R1"] = Reconciliation::Verified;
    const auto recovered = select_base(fleet);
    CHECK(recovered.plans.front().required.empty());
    CHECK(recovered.reservations.blocker("R2", location(8))->protection == Protection::Pending);
    CHECK_FALSE(recovered.reservations.blocker("R2", location(12)));
    complete(fleet, recovered, NotIssued);
    CHECK(fleet.state.queue.empty());
    fleet.snapshot.recovery.clear();
    fleet.execution().pending_extension.reset();
    fleet.accept();
    CHECK(fleet.state.reservations.robots.at("R1").route->pending == PendingExtension{"recovered", 2});
    fleet.execution().rejected_extension_id = "recovered";
    fleet.accept();
    fleet.execution().rejected_extension_id.reset();
    const auto retry = select_base(fleet);
    auto feedback = responses(retry);
    feedback.commands->at("R1").command_id = "recovered";
    CHECK(apply_to(fleet, retry, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
}

TEST_CASE("A recovered pending entry into a dead end protects the known reversal", "[cycle][recovery]") {
    SippFixture fleet({.nodes = {{"J", {0, 0}}, {"T", {0, 5}}},
                       .edges = {{"jt", "J", "T"}, {"tj", "T", "J"}}});
    fleet.set_path("R1", "J", {"jt", "tj"}, 0);
    fleet.execution().pending_extension = PendingExtension{"enter", 1};
    fleet.accept();
    REQUIRE(fleet.state.returns.size() == 1);
    CHECK(fleet.state.returns.front().visit == 2);
    CHECK(fleet.state.returns.front().area.overlaps(location(0).area));
}

TEST_CASE("Recovery keeps a missing participant's old base even with a late observation", "[cycle][recovery]") {
    ReservationFixture fleet;
    complete(fleet, select_base(fleet), Accepted);
    fleet.snapshot.executions.clear();
    fleet.snapshot.robots.clear();
    fleet.snapshot.recovery["R1"] = Reconciliation::MissingHistory;
    fleet.accept();
    const auto& records = fleet.state.reservations.robots.at("R1");
    CHECK(records.unbounded);
    CHECK(records.route->base_end == 3);
    CHECK_FALSE(records.occupancy->confirmed);
    CHECK(records.committed.back().space.visit == 3);
}

TEST_CASE("Queue reconciliation drops a refused command without awarding a pass", "[cycle][recovery]") {
    auto fleet = contest();
    const auto result = select_base(fleet);
    auto feedback = responses(result, Unknown);
    feedback.passages.push_back({south(), "cmd", PassageOutcome::Admitted});
    complete(fleet, result, feedback);
    fleet.snapshot.executions.back().rejected_extension_id = "cmd";
    const auto retry = select_base(fleet);
    complete(fleet, retry, NotIssued);
    const auto& entry = fleet.state.queue.at(west());
    CHECK(entry.since == 0ms);
    CHECK(entry.admitted.empty());
    CHECK(entry.passed.empty());
}

TEST_CASE("An already applied snapshot cannot propose another command", "[cycle][recovery]") {
    MotionFixture fleet;
    const auto result = select_base(fleet);
    const auto feedback = responses(result, Rejected);
    fleet.state = apply_to(fleet, result, feedback).value();
    CHECK(fleet.planner.plan({fleet.environment, fleet.snapshot, fleet.state, {}, {}, AdmissionOptions{}}) ==
          std::unexpected(PlanningError::StaleSnapshot));
    CHECK(apply_to(fleet, result, feedback) == fleet.state);
}

TEST_CASE("An intervening receipt invalidates the newer calculation made without it", "[cycle][recovery]") {
    MotionFixture fleet;
    auto first = select_base(fleet);
    ++fleet.snapshot.id.sequence;
    const auto speculative = select_base(fleet);
    fleet.state = apply_to(fleet, first, responses(first, Unknown)).value();
    CHECK(apply_to(fleet, speculative, responses(speculative)) == std::unexpected(PlanningError::FeedbackMismatch));
    CHECK(fleet.state.reservations.robots.at("R1").route->pending);
}

TEST_CASE("A larger sequence cannot turn the monotonic clock backwards", "[cycle][recovery]") {
    SippFixture fleet;
    next_cycle(fleet, 500ms);
    fleet.accept();
    fleet.snapshot.now -= 1ms;
    CHECK(fleet.plan() == std::unexpected(PlanningError::StaleSnapshot));
    CHECK(fleet.probe() == std::unexpected(PlanningError::StaleSnapshot));
}

TEST_CASE("The next cycle uses the earlier of the heartbeat and the motion deadline", "[cycle][recovery]") {
    MotionFixture fleet;
    SECTION("heartbeat") { CHECK(fleet.plan()->review_at == fleet.snapshot.now + 200ms); }
    SECTION("earlier observation timeout") {
        fleet.execution().max_observation_age = 80ms;
        CHECK(fleet.plan()->review_at == fleet.snapshot.now + 80ms);
    }
    SECTION("missing state") {
        fleet.execution().observation.reset();
        CHECK(fleet.plan()->review_at == fleet.snapshot.now);
    }
    SECTION("saturate near the clock limit") {
        fleet.snapshot.now = Milliseconds::max() - 3ms;
        fleet.snapshot.executions.clear();
        fleet.snapshot.robots.clear();
        CHECK(fleet.plan()->review_at == Milliseconds::max());
    }
}

TEST_CASE("Trial timing cannot change a repeated cycle or its receipt", "[cycle][recovery]") {
    SippFixture fleet;
    fleet.execution().base_end = 1;
    request_move(fleet, "R1", "D");
    const auto first = select_base(fleet);
    const auto feedback = responses(first, Unknown);
    const auto expected = apply_to(fleet, first, feedback).value();
    REQUIRE(fleet.probe());
    const auto repeated = select_base(fleet);
    CHECK(first.plans == repeated.plans);
    CHECK(first.review_at == repeated.review_at);
    CHECK(apply_to(fleet, repeated, feedback) == expected);
    CHECK(fleet.state == PlanningState{});
}

TEST_CASE("A complete command cycle advances the base twice and releases only observed progress", "[cycle]") {
    ReservationFixture fleet;
    const auto first = select_base(fleet, {1});
    complete(fleet, first, Installed);
    auto old = responses(first, Accepted);
    CHECK(apply_to(fleet, first, old) == std::unexpected(PlanningError::FeedbackMismatch));
    fleet.execution().base_end = 2;
    fleet.at_node(1);
    fleet.advance(9s);
    const auto second = select_base(fleet);
    REQUIRE(second.plans.front().previous_end == 2);
    REQUIRE(second.plans.front().base_end == 3);
    auto feedback = responses(second, Accepted);
    feedback.commands->at("R1").command_id = "next";
    complete(fleet, second, feedback);
    CHECK(apply_to(fleet, first, old) == std::unexpected(PlanningError::StaleSnapshot));
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(0)));
    CHECK(fleet.state.reservations.blocker("R2", location(5)));
    CHECK(fleet.state.reservations.blocker("R2", location(8)));
    CHECK(fleet.state.reservations.blocker("R2", location(12)));
    fleet.execution().base_end = 3;
    fleet.at_node(3);
    fleet.advance(21s);
    const auto finish = select_base(fleet);
    CHECK(finish.plans.front().decision == Decision::Keep);
    complete(fleet, finish, NotIssued);
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(5)));
    CHECK(fleet.state.reservations.blocker("R2", location(12))->protection == Protection::Occupied);
}

TEST_CASE("A late refusal of a past attempt cannot cancel the retry", "[cycle]") {
    ReservationFixture fleet;
    complete(fleet, select_base(fleet), Rejected);
    const auto retry = select_base(fleet);
    auto feedback = responses(retry, Unknown);
    feedback.commands->at("R1").command_id = "second";
    complete(fleet, retry, feedback);
    fleet.execution().rejected_extension_id = "cmd";
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    CHECK(fleet.state.reservations.robots.at("R1").route->pending == PendingExtension{"second", 3});
    CHECK(fleet.state.reservations.blocker("R2", location(12))->protection == Protection::Pending);
}

TEST_CASE("Recovery also limits a new PBS calculation until the other command log is known", "[cycle]") {
    SippFixture fleet;
    request_move(fleet, "R1", "D");
    fleet.snapshot.recovery["R2"] = Reconciliation::MissingHistory;
    const auto unknown = select_base(fleet);
    REQUIRE(unknown.plans.size() == 1);
    CHECK(unknown.plans.front().required.empty());
    CHECK_FALSE(fleet.probe());
    complete(fleet, unknown, NotIssued);
    fleet.snapshot.recovery["R2"] = Reconciliation::Verified;
    fleet.add_idle("R2", "D", {12, 0});
    const auto checked = select_base(fleet);
    CHECK(checked.unreconciled.empty());
    CHECK(checked.plans.front().base_end < 3);
}

TEST_CASE("An unconfirmed start can retire only with a matching clearance and observed parking", "[cycle]") {
    SippFixture fleet;
    const auto id = fleet.execution().id;
    start_from_rest(fleet, "D");
    const auto start = select_base(fleet);
    auto feedback = responses(start, Unknown);
    feedback.commands->at("R1").execution = id;
    complete(fleet, start, feedback);
    fleet.snapshot.movements.clear();
    fleet.snapshot.retired.push_back(id);
    const auto parked = fleet.robot().stationary;
    fleet.robot().stationary.reset();
    fleet.accept();
    CHECK(fleet.state.reservations.robots.at("R1").route->pending);
    fleet.robot().stationary = parked;
    ++fleet.robot().stationary->sequence;
    fleet.accept();
    CHECK_FALSE(fleet.state.reservations.robots.at("R1").route);
    CHECK(fleet.state.reservations.blocker("R2", location(0)));
    CHECK_FALSE(fleet.state.reservations.blocker("R2", location(12)));
}

TEST_CASE("Replayed passage events in later snapshots cannot duplicate admission or use", "[cycle]") {
    auto fleet = contest();
    const auto result = select_base(fleet);
    auto initial = responses(result, Unknown);
    initial.passages.push_back({south(), "cmd", PassageOutcome::Admitted});
    complete(fleet, result, initial);
    const auto repeated = select_base(fleet);
    auto repeated_feedback = responses(repeated, NotIssued);
    repeated_feedback.passages = initial.passages;
    const auto next = apply_to(fleet, repeated, repeated_feedback);
    REQUIRE(next);
    CHECK(next->queue.at(west()).admitted.size() == 1);
    CHECK(next->queue.at(west()).passed.empty());
    fleet.state = *next;
    ++fleet.snapshot.id.sequence;
    fleet.snapshot.executions.back().base_end = 1;
    for (int i = 0; i < 2; ++i) {
        const auto now = select_base(fleet);
        auto use = responses(now, NotIssued);
        use.passages.push_back({south(), "cmd", PassageOutcome::Used});
        complete(fleet, now, use);
        CHECK(fleet.state.queue.at(west()).passed.size() == 1);
        CHECK(fleet.state.queue.at(west()).admitted.empty());
    }
}

} // namespace
} // namespace traffic_planning_core::test
