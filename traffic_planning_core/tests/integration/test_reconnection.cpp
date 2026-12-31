#include "../support/CycleFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;
using enum CommandOutcome;

constexpr AdmissionOptions periodic{.horizon = BaseHorizon{8., 4., 200ms}};

void disconnect(ReservationFixture& fleet, Milliseconds time) {
    fleet.sample().connected = false;
    fleet.snapshot.now = time;
    const auto lost = select_base(fleet, periodic);
    REQUIRE(lost.plans.front().required.empty());
    REQUIRE(lost.motion.front().issue == MotionIssue::Disconnected);
    complete(fleet, lost, NotIssued);
    fleet.sample().connected = true;
}

void confirm(ReservationFixture& fleet) {
    const auto& loss = fleet.state.connection_losses.at("R1");
    fleet.snapshot.reconnections["R1"] = {loss.snapshot, fleet.sample().sequence};
}

FlowFixture short_break() {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 3);
    fleet.on_edge(2, {7.8, 0}, 1);
    auto initial = select_base(fleet, periodic);
    REQUIRE(initial.plans.at(0).base_end == 6);
    complete(fleet, initial, NotIssued);
    disconnect(fleet, 4050ms);
    fleet.snapshot.now = 4100ms;
    return fleet;
}

TEST_CASE("A brief outage cannot revive the previous State inside the freshness window", "[reconnect]") {
    auto fleet = short_break();
    SECTION("only the link changed") {}
    SECTION("even a matching marker cannot certify a duplicate") { confirm(fleet); }
    SECTION("the duplicate has a new receive time") {
        fleet.sample().observed_at = fleet.snapshot.now;
        confirm(fleet);
    }
    SECTION("a new State alone is not the answer to the probe") { fleet.tick(4100ms); }
    SECTION("the reply predates the loss") {
        fleet.tick(4100ms);
        fleet.sample().observed_at = 4040ms;
        confirm(fleet);
    }
    SECTION("the reply refers to another observation") {
        confirm(fleet);
        fleet.tick(4100ms);
    }
    SECTION("the reply belongs to a different robot") {
        fleet.tick(4100ms);
        fleet.snapshot.reconnections["R2"] = {fleet.state.connection_losses.at("R1").snapshot, 11};
    }
    const auto held = select_base(fleet, periodic);
    CHECK(held.motion.front().issue == MotionIssue::AwaitingReconnection);
    CHECK_FALSE(held.motion.front().accepted);
    CHECK(held.plans.front().required.empty());
    CHECK(held.plans.front().base_end == 3);
    CHECK_FALSE(held.reservations.robots.at("R1").occupancy->confirmed);
    CHECK(held.connection_losses == fleet.state.connection_losses);
    complete(fleet, held, NotIssued);
    CHECK(fleet.state.observations.at("R1").sequence == 10);
}

TEST_CASE("One confirmed observation at the same location immediately enables extension", "[reconnect]") {
    auto fleet = short_break();
    fleet.tick(4100ms);
    confirm(fleet);
    const auto result = select_base(fleet, periodic);
    REQUIRE(result.motion.at(0).accepted);
    CHECK(result.motion.front().accepted->sequence == 11);
    CHECK(result.connection_losses.empty());
    CHECK(result.plans.front().base_end == 6);
    CHECK(fleet.state.connection_losses.contains("R1"));
    complete(fleet, result, NotIssued);
    CHECK(fleet.state.connection_losses.empty());
    fleet.snapshot.reconnections.clear();
    CHECK(choice(fleet, "R1", periodic).base_end == 6);
}

TEST_CASE("A second outage invalidates the first confirmation before any reply is accepted", "[reconnect]") {
    auto fleet = short_break();
    fleet.tick(4100ms);
    confirm(fleet);
    const auto old = fleet.snapshot.reconnections.at("R1").disconnect_snapshot;
    disconnect(fleet, 4150ms);
    fleet.tick(4200ms);
    auto& reply = fleet.snapshot.reconnections.at("R1");
    reply.observation_sequence = fleet.sample().sequence;
    REQUIRE(old != fleet.state.connection_losses.at("R1").snapshot);
    CHECK(choice(fleet, "R1", periodic).required.empty());
    confirm(fleet);
    CHECK(choice(fleet, "R1", periodic).base_end == 6);
}

TEST_CASE("A discarded reply and a timed route probe cannot settle an outage", "[reconnect]") {
    SippFixture fleet;
    fleet.execution().base_end = 1;
    fleet.accept();
    disconnect(fleet, 50ms);
    fleet.advance(100ms);
    CHECK(fleet.probe() == std::unexpected(PlanningError::InsufficientData));
    confirm(fleet);
    REQUIRE(fleet.probe());
    const auto result = select_base(fleet);
    REQUIRE_FALSE(result.plans.front().required.empty());
    const ExecutionFeedback discarded{result.source, ApplicationStatus::Discarded};
    CHECK(apply_to(fleet, result, discarded).value() == fleet.state);
    fleet.snapshot.reconnections.clear();
    CHECK(choice(fleet).required.empty());
}

TEST_CASE("A mismatched or unusable reply leaves all prior rights in force", "[reconnect]") {
    ReservationFixture fleet;
    fleet.accept();
    disconnect(fleet, 4050ms);
    fleet.advance(4100ms);
    fleet.at_node(1);
    confirm(fleet);
    SECTION("lost order") { fleet.sample().execution.order_id.clear(); }
    SECTION("wrong revision") { ++fleet.sample().execution.revision; }
    SECTION("wrong map") { fleet.sample().execution.environment = {"other", 1, 1}; }
    SECTION("no localization") { fleet.sample().localized = false; }
    SECTION("interrupted motion") { fleet.sample().status = MotionStatus::Interrupted; }
    SECTION("past the end of base") { fleet.at_node(2); }
    SECTION("wrong visit") { fleet.sample().node_id = "A"; }
    SECTION("off the route") { fleet.sample().position = Point{5, 2}; }
    SECTION("expired") { fleet.snapshot.now += 501ms; }
    SECTION("no observation") { fleet.execution().observation.reset(); }
    const auto held = select_base(fleet);
    CHECK_FALSE(held.motion.front().accepted);
    CHECK(held.plans.front().required.empty());
    const auto& prior = fleet.state.reservations.robots.at("R1");
    const auto& after = held.reservations.robots.at("R1");
    CHECK(after.route == prior.route);
    CHECK(after.committed == prior.committed);
    CHECK(after.occupancy == prior.occupancy);
    complete(fleet, held, NotIssued);
    CHECK(fleet.state.connection_losses.contains("R1"));
    CHECK(fleet.state.observations.at("R1").visit == 0);
}

TEST_CASE("Reconnection does not acknowledge a command lost in transmission", "[reconnect]") {
    ReservationFixture fleet;
    complete(fleet, select_base(fleet, {1}), Unknown);
    disconnect(fleet, 4050ms);
    fleet.advance(4100ms);
    fleet.at_node(1);
    confirm(fleet);
    const auto waiting = select_base(fleet);
    REQUIRE(waiting.motion.front().accepted);
    CHECK(waiting.connection_losses.empty());
    CHECK(waiting.plans.front().required.empty());
    CHECK(waiting.reservations.robots.at("R1").route->pending == PendingExtension{"cmd", 2});
    CHECK(waiting.reservations.blocker("R2", location(8))->protection == Protection::Pending);
    CHECK_FALSE(waiting.reservations.blocker("R2", location(0)));
    complete(fleet, waiting, NotIssued);
    fleet.snapshot.reconnections.clear();
    SECTION("delivery confirmed") {
        fleet.execution().base_end = 2;
        fleet.at_node(2);
        fleet.advance(4200ms);
        CHECK(choice(fleet).previous_end == 2);
    }
    SECTION("delivery ruled out") {
        fleet.execution().rejected_extension_id = "cmd";
        CHECK(choice(fleet).previous_end == 1);
    }
    CHECK(choice(fleet).base_end == 3);
}

TEST_CASE("A recovered State releases the origin only when the load has cleared it", "[reconnect]") {
    ReservationFixture fleet;
    fleet.robot().geometry = loaded_robot();
    fleet.accept();
    disconnect(fleet, 4050ms);
    fleet.advance(4100ms);
    fleet.on_edge(0, {1., 0});
    confirm(fleet);
    fleet.accept();
    REQUIRE(fleet.state.connection_losses.empty());
    CHECK(fleet.state.reservations.blocker("R2", location(0)));
    fleet.snapshot.reconnections.clear();
    fleet.advance(4200ms);
    fleet.on_edge(0, {2., 0});
    CHECK_FALSE(fleet.table().blocker("R2", location(0)));
}

TEST_CASE("An offline robot holds its corridor while a separate route remains available", "[reconnect]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {5, 0}}, {"P", {5, -4}},
                                 {"X", {0, 10}}, {"Y", {5, 10}}},
                       .edges = {{"ab", "A", "B"}, {"pb", "P", "B"}, {"xy", "X", "Y"}}});
    fleet.set_path("R1", "A", {"ab"}, 1);
    fleet.set_path("R2", "X", {"xy"}, 0);
    fleet.set_path("R3", "P", {"pb"}, 0);
    fleet.accept();
    fleet.snapshot.recovery["R1"] = Reconciliation::Disconnected;
    fleet.execution().observation.reset();
    fleet.accept();
    fleet.snapshot.recovery.clear();
    REQUIRE(fleet.state.connection_losses.contains("R1"));
    CHECK_FALSE(fleet.state.reservations.robots.at("R1").unbounded);
    CHECK(choice(fleet, "R2").base_end == 1);
    CHECK(choice(fleet, "R3").required.empty());
}

TEST_CASE("The protected return from a dead end survives a loss and an unsolicited State", "[reconnect]") {
    SippFixture fleet({.nodes = {{"J", {0, 0}}, {"T", {0, 5}}},
                       .edges = {{"jt", "J", "T"}, {"tj", "T", "J"}}});
    fleet.set_path("R1", "J", {"jt", "tj"}, 1);
    fleet.accept();
    const auto exits = fleet.state.returns;
    REQUIRE(exits.size() == 1);
    disconnect(fleet, 50ms);
    CHECK(fleet.state.returns == exits);
    fleet.at_node(1);
    fleet.advance(100ms);
    fleet.accept();
    CHECK(fleet.state.returns == exits);
    CHECK(choice(fleet).required.empty());
    confirm(fleet);
    CHECK(choice(fleet).base_end == 2);
}

TEST_CASE("An idle robot must answer the current probe before starting a mission", "[reconnect]") {
    SippFixture fleet;
    start_from_rest(fleet, "D");
    complete(fleet, select_base(fleet), NotIssued);
    fleet.snapshot.recovery["R1"] = Reconciliation::Disconnected;
    fleet.snapshot.now = 50ms;
    complete(fleet, select_base(fleet), NotIssued);
    fleet.snapshot.recovery.clear();
    fleet.snapshot.now = 100ms;
    const auto loss = fleet.state.connection_losses.at("R1");
    auto& parked = *fleet.robot().stationary;
    parked.observed_at = fleet.snapshot.now;
    fleet.snapshot.reconnections["R1"] = {loss.snapshot, parked.sequence};
    CHECK(choice(fleet).required.empty());
    ++parked.sequence;
    CHECK(choice(fleet).required.empty());
    fleet.snapshot.reconnections["R1"] = {loss.snapshot, parked.sequence};
    const auto start = select_base(fleet);
    CHECK(start.connection_losses.empty());
    CHECK_FALSE(start.plans.front().required.empty());
}

TEST_CASE("Recovery of the journal and of the link are independent requirements", "[reconnect]") {
    ReservationFixture fleet;
    fleet.accept();
    disconnect(fleet, 4050ms);
    fleet.snapshot.recovery["R1"] = Reconciliation::MissingHistory;
    fleet.accept();
    fleet.snapshot.recovery.clear();
    fleet.advance(4100ms);
    confirm(fleet);
    const auto held = select_base(fleet);
    CHECK(held.connection_losses.contains("R1"));
    CHECK(held.reservations.robots.at("R1").unbounded);
    CHECK(held.plans.front().required.empty());
    fleet.snapshot.recovery["R1"] = Reconciliation::Verified;
    const auto ready = select_base(fleet);
    CHECK(ready.connection_losses.empty());
    CHECK(ready.unreconciled.empty());
    CHECK(ready.plans.front().decision == Decision::Extend);
}

TEST_CASE("A probe response can resume the same node after loss without telemetry", "[reconnect]") {
    ReservationFixture fleet;
    fleet.accept();
    const auto current = fleet.snapshot;
    fleet.snapshot.executions.clear();
    fleet.snapshot.robots.clear();
    fleet.snapshot.recovery["R1"] = Reconciliation::Disconnected;
    fleet.snapshot.now = 4050ms;
    fleet.accept();
    REQUIRE(fleet.state.connection_losses.contains("R1"));
    CHECK(fleet.state.reservations.blocker("R2", location(5)));
    fleet.snapshot.executions = current.executions;
    fleet.snapshot.robots = current.robots;
    fleet.snapshot.recovery.clear();
    fleet.advance(4100ms);
    CHECK(choice(fleet).required.empty());
    confirm(fleet);
    CHECK(choice(fleet).decision == Decision::Extend);
}

TEST_CASE("The first observation of a new execution has its own sequence after a lost start", "[reconnect]") {
    SippFixture fleet;
    auto path = fleet.execution();
    start_from_rest(fleet, "D");
    const auto start = select_base(fleet, {1});
    auto feedback = responses(start, Unknown);
    feedback.commands->at("R1").execution = path.id;
    complete(fleet, start, feedback);
    fleet.snapshot.movements.clear();
    fleet.robot().stationary.reset();
    fleet.snapshot.executions.push_back(path);
    fleet.execution().observation.reset();
    fleet.snapshot.recovery["R1"] = Reconciliation::Disconnected;
    fleet.snapshot.now = 50ms;
    fleet.accept();
    REQUIRE(fleet.state.reservations.robots.at("R1").route->pending);
    fleet.snapshot.recovery.clear();
    fleet.execution().base_end = start.plans.front().base_end;
    fleet.execution().observation = path.observation;
    fleet.sample().sequence = 0;
    fleet.advance(100ms);
    confirm(fleet);
    const auto resumed = select_base(fleet);
    REQUIRE(resumed.motion.front().accepted);
    CHECK(resumed.motion.front().accepted->sequence == 1);
    CHECK(resumed.connection_losses.empty());
    CHECK_FALSE(resumed.reservations.robots.at("R1").route->pending);
}

TEST_CASE("Interruption between reviews preserves every possible grant and fences old results", "[reconnect]") {
    ReservationFixture fleet;
    const auto decision = select_base(fleet);
    REQUIRE_FALSE(decision.plans.front().required.empty());
    complete(fleet, decision, Installed);
    const auto& prior = fleet.state.reservations.robots.at("R1");
    const auto old = fleet.plan().value();
    const Interruption event{fleet.snapshot.id, 4010ms, "R1"};
    const auto lost = fleet.planner.interrupt(fleet.state, event).value();
    const auto& protected_robot = lost.reservations.robots.at("R1");
    CHECK(protected_robot.route == prior.route);
    CHECK(protected_robot.committed == prior.committed);
    CHECK_FALSE(protected_robot.occupancy->confirmed);
    CHECK(protected_robot.planned.empty());
    CHECK(lost.commands == fleet.state.commands);
    CHECK(lost.returns == fleet.state.returns);
    CHECK_FALSE(fleet.planner.interrupt(lost, event));
    CHECK_FALSE(fleet.planner.apply_feedback(lost, old, responses(old, NotIssued)));
}

TEST_CASE("A missing journal survives ordinary reviews until the exact loss is reconciled", "[reconnect]") {
    ReservationFixture fleet;
    fleet.state = fleet.planner.interrupt(fleet.state,
        {fleet.snapshot.id, fleet.snapshot.now, "R1", Reconciliation::MissingHistory}).value();
    ++fleet.snapshot.id.sequence;
    const auto waiting = fleet.plan().value();
    CHECK(waiting.reservations.robots.at("R1").unbounded);
    CHECK(waiting.unreconciled.contains("R1"));
    fleet.advance(4010ms);
    fleet.snapshot.recovery["R1"] = Reconciliation::Verified;
    confirm(fleet);
    const auto verified = fleet.plan().value();
    CHECK(verified.connection_losses.empty());
    CHECK(verified.unreconciled.empty());
    CHECK_FALSE(verified.reservations.robots.at("R1").unbounded);
}

} // namespace
} // namespace traffic_planning_core::test
