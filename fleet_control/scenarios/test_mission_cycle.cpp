#include "PlanningScenario.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <chrono>
#include <iterator>
#include <string>
#include <utility>
#include <variant>

namespace fleet_control::planning::scenarios {
namespace {

using namespace std::chrono_literals;
using dispatch::Delivery;
using dispatch::Handling;
using maps_test::fails_with;
using snapshots::Change;
constexpr auto travel_time = 4s; // 4 м при ограничении 1 м/с. Меняем только часы сценария.

wire::AddMissionResponse start(PlanningScenario& trip) {
    trip.submit();
    REQUIRE(trip.submitted());
    CHECK(trip.submitted()->state == "ASSIGNED");
    CHECK(trip.submitted()->robot_id == "R6");
    REQUIRE(trip.assignments() == 1);
    REQUIRE(trip.commands() == 1);
    const auto routes = trip.routes("floor");
    REQUIRE(routes.size() == 1);
    CHECK(routes.front().edges.empty());
    CHECK(routes.front().planned_edges == std::vector<std::string>{"ax", "xb", "bc"});
    CHECK(trip.routes("other").empty());
    trip.update([&](MapPlanningContext& map) {
        REQUIRE(map.binding("R6"));
        CHECK(map.binding("R6")->mission.mission_id == "M");
        const auto& route = map.state().reservations.robots.at("R6").route;
        REQUIRE(route);
        REQUIRE(route->pending);
        CHECK(route->pending->end_visit == 2);
        auto& first = trip.command(0);
        fails_with(first.request.take(map, first.ticket, {}, trip.now()), MapFailure::JournalRequired);
    });
    const auto request = std::get<wire::AddMissionRequest>(trip.send());
    CHECK(request.attempt() == 0);
    CHECK(trip.journal.at(0).command().kind() == db::CONTROL_COMMAND_KIND_ADD_MISSION);
    return trip.peer.accept(request);
}

Handling progress(PlanningScenario& trip, MapPlanningContext& map, Exchange& exchange) {
    trip.receive_status();
    const auto& live = trip.peer.current();
    return exchange.request.observe(map, exchange.ticket, live.instance_id(), live.status(), trip.now()).value();
}

void reach_boundary(PlanningScenario& trip) {
    const auto ack = start(trip);
    // Первое подтверждение заказа пришло уже из B. Ранний State в A проверяем отдельно.
    trip.peer.arrive_at_b();
    trip.update([&](MapPlanningContext& map) {
        auto& first = trip.command(0);
        CHECK(first.request.acknowledge(map, first.ticket, ack, trip.now()).value() == Handling::AwaitingRobot);
        CHECK(progress(trip, map, first) == Handling::AwaitingState);
        CHECK(map.state().reservations.robots.at("R6").route.value().pending);
    });
    REQUIRE(trip.submitted()->state == "RUNNING");
    REQUIRE(trip.publish(trip.sample(travel_time)) == Change::Updated);
    REQUIRE(trip.commands() == 2);
    const auto routes = trip.routes("floor");
    REQUIRE(routes.size() == 1);
    CHECK(routes.front().nodes == std::vector<std::string>{"B"});
    CHECK(routes.front().planned_edges == std::vector<std::string>{"bc"});
    trip.update([](MapPlanningContext& map) {
        const auto& route = map.state().reservations.robots.at("R6").route.value();
        REQUIRE(route.pending);
        CHECK(route.base_end == 2);
        CHECK(route.pending->end_visit == 3);
        CHECK(map.observation_metrics().waits.active == 1);
    });
}

void extend(PlanningScenario& trip) {
    const auto request = std::get<wire::ExtendMissionRequest>(trip.send());
    CHECK(request.revision() == 1);
    CHECK(request.released_nodes() == 4);
    const auto ack = trip.peer.accept(request);
    trip.update([&](MapPlanningContext& map) {
        auto& next = trip.command(1);
        CHECK(next.request.acknowledge(map, next.ticket, ack, trip.now()).value() == Handling::AwaitingRobot);
        CHECK(progress(trip, map, next) == Handling::AwaitingRobot);
        trip.peer.confirm_extension();
        CHECK(progress(trip, map, next) == Handling::AwaitingState);
        CHECK(map.state().reservations.robots.at("R6").route.value().base_end == 2);
    });
    REQUIRE(trip.publish(trip.sample()) == Change::Updated);
    trip.update([](MapPlanningContext& map) {
        const auto& route = map.state().reservations.robots.at("R6").route.value();
        CHECK_FALSE(route.pending);
        CHECK(route.base_end == 3);
        CHECK(route.execution.revision == 1);
    });
}

void close_journal(PlanningScenario& trip, const MapPlanningContext& map, recovery::Status expected) {
    const auto* completion = map.recovered_completion("R6");
    REQUIRE(completion);
    REQUIRE(completion->status == expected);
    const auto close = dispatch::closure_request(map, "R6").value();
    REQUIRE(close.dispatch_final_version() == trip.peer.checkpoint().checkpoint_version());
    REQUIRE(close.robot_id() == "R6");
    REQUIRE(close.mission_id() == "M");
    REQUIRE(close.attempt() == 0);
    REQUIRE(close.command_ids_size() == std::ssize(trip.journal));
    for (const auto& entry : trip.journal) {
        REQUIRE_FALSE(entry.resolved());
        REQUIRE(std::ranges::contains(close.command_ids(), entry.command().command_id()));
    }
    for (auto& entry : trip.journal) entry.set_resolved(true);
}

void release_at(PlanningScenario& trip, const std::string& node, recovery::Status expected) {
    trip.update([&](MapPlanningContext& map) {
        REQUIRE(map.observation("R6"));
        CHECK(map.observation("R6")->state.facts.node_id == node);
        const auto& robot = map.state().reservations.robots.at("R6");
        CHECK_FALSE(robot.route);
        REQUIRE(robot.occupancy);
        CHECK(robot.occupancy->confirmed);
        REQUIRE(map.binding("R6"));
        close_journal(trip, map, expected);
        map.release_assignment("R6", map.binding("R6")->source).value();
        CHECK_FALSE(map.binding("R6"));
        CHECK_FALSE(dispatch::closure_request(map, "R6"));
    });
    trip.settle();
}

TEST_CASE("A queued mission obtains two grants and releases the route only after stopping at C") {
    PlanningScenario trip;
    reach_boundary(trip);
    extend(trip);
    trip.update([](MapPlanningContext& map) {
        const auto waits = map.observation_metrics().waits;
        CHECK(waits.active == 0);
        CHECK(waits.until_extension.count == 1);
        CHECK(waits.until_extension.last == 10ms);
    });

    trip.peer.finish();
    REQUIRE(trip.peer.current().status().state() == api::MISSION_STATE_COMPLETED);
    trip.publish(trip.sample(travel_time), [&](MapPlanningContext& map) {
        map.confirm_stop(trip.command(1).ticket->command->next.id).value();
        REQUIRE(map.binding("R6"));
        fails_with(map.release_assignment("R6", map.binding("R6")->source), MapFailure::UnconfirmedStop);
    });
    const auto check = trip.interrupt(recovery::Cause::Recheck);
    REQUIRE(trip.restore(check, trip.sample()));
    release_at(trip, "C", recovery::Status::Completed);
    CHECK(trip.assignments() == 1);
    CHECK(trip.commands() == 2);
    CHECK(trip.journal.size() == 2);
}

TEST_CASE("An early status and repeated replies cannot issue a second start") {
    PlanningScenario trip;
    const auto ack = start(trip);
    trip.update([&](MapPlanningContext& map) {
        auto& first = trip.command(0);
        fails_with(first.request.take(map, first.ticket, trip.journal.front(), trip.now()), MapFailure::AlreadyHandedOff);
        CHECK(progress(trip, map, first) == Handling::AwaitingDispatch);
        CHECK(first.request.acknowledge(map, first.ticket, ack, trip.now()).value() == Handling::AwaitingState);
        CHECK(first.request.acknowledge(map, first.ticket, ack, trip.now()).value() == Handling::Duplicate);
    });
    const auto state = trip.sample();
    trip.publish(state, [&](MapPlanningContext& map) {
        CHECK(progress(trip, map, trip.command(0)) == Handling::Duplicate);
        CHECK(map.state().reservations.robots.at("R6").route.value().base_end == 2);
    });
    REQUIRE(trip.commands() == 1);
    CHECK(trip.publish(state) == Change::Duplicate);
    trip.update([](MapPlanningContext& map) { CHECK(map.observation_metrics().states.duplicates == 1); });
    CHECK(trip.commands() == 1);

    // После X остаётся одно ребро до B, пора продлевать без остановки.
    trip.peer.arrive_at_x();
    trip.publish(trip.sample(travel_time / 2), [&](MapPlanningContext& map) {
        CHECK(progress(trip, map, trip.command(0)) == Handling::Progress);
    });
    REQUIRE(trip.commands() == 2);
    REQUIRE(trip.command(1).ticket->command->previous);
    CHECK(trip.command(1).ticket->command->previous->confirmed_node == "X");
    CHECK(trip.journal.size() == 1);
    extend(trip);
    CHECK(trip.journal.at(1).command().kind() == db::CONTROL_COMMAND_KIND_EXTEND_MISSION);

    // Заказ уже продлён до C. Проезд B меняет прогресс, но не создаёт ещё одну команду.
    trip.peer.arrive_at_b();
    trip.publish(trip.sample(travel_time / 2), [&](MapPlanningContext& map) {
        auto& current = trip.command(1);
        CHECK(progress(trip, map, current) == Handling::Progress);
        CHECK(progress(trip, map, current) == Handling::Duplicate);
    });
    const auto routes = trip.routes("floor");
    REQUIRE(routes.size() == 1);
    CHECK(routes.front().nodes == std::vector<std::string>{"B", "C"});
    CHECK(routes.front().edges == std::vector<std::string>{"bc"});
    CHECK(routes.front().planned_edges.empty());
    CHECK(trip.commands() == 2);
    CHECK(trip.journal.size() == 2);
}

TEST_CASE("Completion before the Extend reply is matched to the stopped State exactly once") {
    PlanningScenario trip;
    reach_boundary(trip);
    const auto ack = trip.peer.accept(std::get<wire::ExtendMissionRequest>(trip.send()));
    trip.peer.confirm_extension();
    trip.peer.finish();
    trip.update([&](MapPlanningContext& map) {
        CHECK(progress(trip, map, trip.command(1)) == Handling::AwaitingDispatch);
    });
    trip.publish(trip.sample(travel_time), [&](MapPlanningContext& map) {
        auto& next = trip.command(1);
        CHECK(next.request.acknowledge(map, next.ticket, ack, trip.now()).value() == Handling::Accepted);
        CHECK(progress(trip, map, next) == Handling::Duplicate);
    });
    const auto check = trip.interrupt(recovery::Cause::Recheck);
    REQUIRE(trip.restore(check, trip.sample()));
    release_at(trip, "C", recovery::Status::Completed);
    CHECK(trip.commands() == 2);
}

TEST_CASE("A lost Add reply preserves A-B until a new connection verifies the same execution") {
    PlanningScenario trip;
    const auto late = start(trip);
    trip.update([&](MapPlanningContext& map) {
        CHECK(map.report_command(trip.command(0).ticket, Delivery::Unknown, trip.now()).value() == Handling::Unknown);
    });
    trip.settle();
    const auto loss = trip.interrupt(recovery::Cause::LinkLost);
    trip.peer.arrive_at_b();
    const auto stale = trip.restore(loss, trip.sample(travel_time));
    REQUIRE_FALSE(stale);
    CHECK(std::get<snapshots::Issue>(stale.error().reason) == snapshots::Issue::WrongSession);
    trip.update([&](MapPlanningContext& map) {
        CHECK(map.recovering("R6"));
        CHECK(map.state().reservations.robots.at("R6").route.value().pending);
        auto& first = trip.command(0);
        fails_with(first.request.acknowledge(map, first.ticket, late, trip.now()), MapFailure::RecoveryRequired);
    });
    REQUIRE(trip.commands() == 1);
    trip.peer.reconnect();
    REQUIRE(trip.restore(loss, trip.sample()));
    REQUIRE(trip.commands() == 2);
    CHECK(trip.command(1).ticket->command->previous_end() == 2);
    extend(trip);
    CHECK(trip.assignments() == 1);
    CHECK(trip.journal.size() == 2);
}

TEST_CASE("A fresh Control protects an in-flight extension and restores it without issuing it again") {
    PlanningScenario previous;
    reach_boundary(previous);
    const auto in_flight = std::get<wire::ExtendMissionRequest>(previous.send());

    PlanningScenario restarted;
    const auto reboot = restarted.restart_after(previous);
    restarted.update([](MapPlanningContext& map) {
        CHECK(map.state().unreconciled.contains("R6"));
        CHECK_FALSE(map.binding("R6"));
    });
    REQUIRE(restarted.restore(reboot, restarted.sample()));
    restarted.update([&](MapPlanningContext& map) {
        REQUIRE(map.binding("R6"));
        CHECK(map.binding("R6")->mission.mission_id == "M");
        const auto& route = map.state().reservations.robots.at("R6").route.value();
        CHECK(route.base_end == 2);
        REQUIRE(route.pending);
        CHECK(route.pending->end_visit == 3);
        CHECK(route.pending->command_id == restarted.journal.at(1).command().command_id());
    });

    restarted.peer.accept(in_flight);
    restarted.peer.confirm_extension();
    const auto check = restarted.interrupt(recovery::Cause::Recheck);
    REQUIRE(restarted.restore(check, restarted.sample()));
    restarted.update([](MapPlanningContext& map) {
        const auto& route = map.state().reservations.robots.at("R6").route.value();
        CHECK_FALSE(route.pending);
        CHECK(route.base_end == 3);
    });
    CHECK(restarted.assignments() == 0);
    CHECK(restarted.commands() == 0);
    CHECK(restarted.journal.size() == 2);
}

TEST_CASE("Cancellation retains B-C until the terminal checkpoint agrees with a stopped State at B") {
    PlanningScenario trip;
    reach_boundary(trip);
    extend(trip);
    trip.cancel();
    REQUIRE(trip.peer.current().status().state() == api::MISSION_STATE_CANCELING);
    const auto check = trip.interrupt(recovery::Cause::Recheck);
    trip.update([&](MapPlanningContext& map) {
        REQUIRE(map.binding("R6"));
        fails_with(map.release_assignment("R6", map.binding("R6")->source), MapFailure::RecoveryRequired);
        CHECK_FALSE(dispatch::closure_request(map, "R6"));
        CHECK(map.state().reservations.robots.at("R6").route.value().base_end == 3);
    });

    trip.peer.finish();
    auto moving = trip.sample();
    moving.set_driving(true);
    fails_with(trip.restore(check, moving), MapFailure::UnconfirmedStop);
    REQUIRE(trip.restore(check, trip.sample()));
    REQUIRE(trip.journal.size() == 3);
    release_at(trip, "B", recovery::Status::Cancelled);
    CHECK(trip.commands() == 2);
}

TEST_CASE("An unsent reservation blocks a map change until cancellation and cannot cross versions") {
    PlanningScenario trip;
    trip.submit();
    REQUIRE(trip.commands() == 1);
    trip.update([](MapPlanningContext& map) { map.stage(maps_test::prepare(maps_test::updated)).value(); });
    const auto failure = trip.wait_for_failure();
    CHECK(std::get<MapFailure>(failure.reason) == MapFailure::PendingCommand);
    const auto old = trip.command(0).ticket;
    trip.update([&](MapPlanningContext& map) {
        CHECK(map.environment().id == maps_test::original);
        REQUIRE(map.binding("R6"));
        db::StoredControlCommand stored;
        auto& prepared = trip.command(0).request;
        *stored.mutable_command() = prepared.journal(old).value();
        fails_with(prepared.take(map, old, stored, trip.now()), MapFailure::OutdatedResult);
        REQUIRE(map.discard_replacement(maps_test::updated));
        CHECK(map.report_command(old, Delivery::CancelledBeforeSend, trip.now()).value() == Handling::CancelledBeforeSend);
        map.release_assignment("R6", map.binding("R6")->source).value();
    });
    trip.settle();
    trip.update([](MapPlanningContext& map) { map.stage(maps_test::prepare(maps_test::updated)).value(); });
    trip.settle();
    trip.update([&](MapPlanningContext& map) {
        CHECK(map.environment().id == maps_test::updated);
        CHECK_FALSE(map.binding("R6"));
        CHECK_FALSE(map.state().reservations.robots.at("R6").route);
        fails_with(map.report_command(old, Delivery::Acknowledged, trip.now()), MapFailure::InvalidCommand);
    });
    CHECK(trip.commands() == 1);
    CHECK(trip.journal.empty());
}

} // namespace
} // namespace fleet_control::planning::scenarios
