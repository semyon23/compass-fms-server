#include "AssignmentFixture.hpp"

#include <array>
#include <utility>

namespace fleet_control::planning::assignment_test {
namespace {

using dispatch::Delivery;
using dispatch::Handling;
using dispatch::RobotReply;
using dispatch::Ticket;
constexpr traffic::BaseHorizon horizon{8., 4.};

dispatch::Tickets reserve(MapPlanningContext& map, std::span<const dispatch::Selection> selected) {
    bind_selected(map, selected.size());
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    const auto offers = map.command_offers();
    REQUIRE(offers);
    return map.install_commands(*offers, selected, 2s).value();
}

Ticket reserve_one(MapPlanningContext& map) {
    const std::array selected{dispatch::Selection{"R6", "c6"}};
    return reserve(map, selected).front();
}

snapshots::LiveState started(const MapPlanningContext& map, const Ticket& ticket) {
    const auto& command = *ticket->command;
    auto state = map.observation(command.next.id.robot_id)->state;
    state.facts.idle = false;
    state.facts.route_pending = true;
    state.facts.mission_id = command.binding.mission.mission_id;
    state.facts.order_id = command.next.id.order_id;
    state.facts.order_update = command.order_update;
    state.facts.next_edge = snapshots::ReleasedEdge{command.next.edges.at(0), 1};
    return state;
}

void receive(MapPlanningContext& map, snapshots::LiveState state, snapshots::Milliseconds elapsed) {
    ++state.stamp.header_id;
    const auto at = fixture::arrival.wall + (elapsed - fixture::arrival.elapsed);
    state.stamp.received_at = at;
    const auto arrival = elapsed < 2s ? fixture::arrival : snapshots::ClockSample{at, elapsed};
    map.observe(std::move(state), arrival, 500ms).value();
}

const RobotReply accepted{RobotReply::Result::Accepted, 0, "A"};
const RobotReply rejected{RobotReply::Result::Rejected, 0, "A"};

TEST_CASE("Progress on an accepted order needs matching State and Dispatch before extending at B") {
    PlanningRegistry registry{release_to_b};
    auto& map = add(registry);
    park(map);
    map.set_queue({{request("M", "C")}, {}});
    const auto ticket = reserve_one(map);
    REQUIRE(ticket->command->next.base_end == 1);
    map.take_command(ticket, 2s).value();
    REQUIRE(map.report_command(ticket, accepted, 2s).value() == Handling::AwaitingState);
    receive(map, started(map, ticket), 2010ms);
    const auto installed = map.state();

    auto at_b = map.observation("R6")->state;
    at_b.facts.node_id = "B";
    at_b.facts.node_sequence = 2;
    at_b.facts.position.x = 4.;
    at_b.facts.next_edge.reset();
    at_b.facts.extension_requested = true;
    const RobotReply stop{RobotReply::Result::Accepted, 1, "B", true};
    auto settings = fixture::context;
    settings.clock = {fixture::arrival.wall + 20ms, 2020ms};
    const auto check_hold = [&] {
        const auto work = map.begin(settings, dispatch::Mode::Prepare).value();
        CHECK(work->holds.at("R6") == movement::Hold::AwaitingProgress);
        REQUIRE(work->inputs.traffic.executions.size() == 1);
        CHECK(work->inputs.traffic.executions.front().extension_access == traffic::ExtensionAccess::ProtectOnly);
        CHECK(work->inputs.traffic.movements.empty());
        REQUIRE(map.abandon(work->id()));
        CHECK_FALSE(map.command_offers());
    };
    SECTION("State arrives first") {
        receive(map, at_b, 2020ms);
        check_hold();
        CHECK(map.report_command(ticket, stop, 2030ms).value() == Handling::Progress);
    }
    SECTION("Dispatch arrives first") {
        CHECK(map.report_command(ticket, stop, 2020ms).value() == Handling::AwaitingState);
        check_hold();
        receive(map, at_b, 2030ms);
    }
    CHECK(map.report_command(ticket, stop, 2030ms).value() == Handling::Duplicate);
    fails_with(map.report_command(ticket, accepted, 2030ms), MapFailure::InvalidCommand);
    CHECK(map.state() == installed);

    settings.clock = {fixture::arrival.wall + 30ms, 2030ms};
    const auto work = map.begin(settings, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2030ms).value();
    const auto offers = map.command_offers();
    REQUIRE(offers);
    const auto& next = *offers->commands.at("R6");
    CHECK(next.decision == traffic::Decision::Extend);
    CHECK(next.previous_end() == 1);
    CHECK(next.next.base_end == 2);
    const auto status = map.movement_status();
    REQUIRE(status.routes.size() == 1);
    CHECK(status.routes.front().progress_source == "mission_stream");
    CHECK(status.routes.front().nodes == std::vector<std::string>{"B"});
    CHECK(status.routes.front().edges.empty());
    CHECK(status.routes.front().planned_edges == std::vector<std::string>{"bc"});

    const std::array selected{dispatch::Selection{"R6", "extend-2"}};
    const auto extension = map.install_commands(*offers, selected, 2030ms).value().front();
    const auto frame = map.traffic_frame();
    const auto& journey = frame.journeys.at("R6");
    REQUIRE(journey.confirmed);
    CHECK(journey.confirmed->issued.base_end == 1);
    REQUIRE(journey.pending == extension);
    CHECK(journey.pending->command->next.base_end == 2);
    REQUIRE(journey.history.issue);
    CHECK(journey.history.issue->command_id == ticket->command_id);
    CHECK(journey.history.issue->after_m == 4.);
    map.take_command(extension, 2030ms).value();
    map.report_command(extension, Delivery::Unknown, 2030ms).value();
    const auto uncertain = map.traffic_frame();
    const auto& waiting = uncertain.journeys.at("R6");
    REQUIRE(waiting.unknown);
    CHECK(waiting.confirmed->issued.base_end == 1);
    CHECK(waiting.history.issue->outcome == traffic::CommandOutcome::Unknown);
    CHECK_FALSE(waiting.history.issue->acknowledged_at);
    CHECK_FALSE(waiting.history.issue->after_m);
    CHECK_FALSE(journey.unknown);
}

TEST_CASE("An intermediate visit advances the view once and cannot expand the accepted base") {
    PlanningRegistry registry{horizon};
    auto& map = add(registry);
    park(map);
    map.set_queue({{request("M", "C")}, {}});
    const auto ticket = reserve_one(map);
    REQUIRE(ticket->command->next.base_end == 2);
    map.take_command(ticket, 2s).value();
    receive(map, started(map, ticket), 2010ms);
    REQUIRE(map.report_command(ticket, accepted, 2010ms).value() == Handling::Accepted);
    const auto before = map.state();
    const auto invalid = [&](RobotReply reply) {
        fails_with(map.report_command(ticket, reply, 2010ms), MapFailure::InvalidCommand);
    };
    invalid({RobotReply::Result::Accepted, 1, "C"});
    invalid({RobotReply::Result::Accepted, 1, "B", true});
    invalid({RobotReply::Result::Accepted, 1, "B", false, 1});
    invalid({RobotReply::Result::Accepted, 3, "D"});
    auto state = map.observation("R6")->state;
    state.facts.node_id = "B";
    state.facts.node_sequence = 2;
    state.facts.position.x = 4.;
    state.facts.next_edge = snapshots::ReleasedEdge{"bc", 3};
    receive(map, std::move(state), 2020ms);
    const RobotReply visit{RobotReply::Result::Accepted, 1, "B"};
    CHECK(map.report_command(ticket, visit, 2600ms).value() == Handling::AwaitingState);
    CHECK(map.movement_status().routes.at(0).edges.size() == 2);
    receive(map, map.observation("R6")->state, 2610ms);
    CHECK(map.movement_status().routes.at(0).edges == std::vector<std::string>{"bc"});
    CHECK(map.state() == before);
}

TEST_CASE("One robot accepts and the other loses its response before refusing the start") {
    PlanningRegistry registry{horizon};
    auto& map = parallel(registry);
    const std::array selected{dispatch::Selection{"R6", "c6"}, dispatch::Selection{"R7", "c7"}};
    const auto tickets = reserve(map, selected);
    const auto& r6 = tickets.at(0);
    const auto& r7 = tickets.at(1);
    map.take_command(r6, 2s).value();
    map.take_command(r7, 2s).value();
    CHECK(map.report_command(r7, Delivery::Unknown, 2s).value() == Handling::Unknown);
    const auto protected_r7 = map.state().reservations.robots.at("R7");
    CHECK(map.report_command(r6, Delivery::Acknowledged, 2s).value() == Handling::AwaitingRobot);
    CHECK(map.report_command(r6, accepted, 2s).value() == Handling::AwaitingState);
    REQUIRE(map.state().reservations.robots.at("R6").route->pending);
    receive(map, started(map, r6), 2010ms);
    const auto confirmed_r6 = map.state().reservations.robots.at("R6");
    CHECK(confirmed_r6.route->base_end == 1);
    CHECK_FALSE(confirmed_r6.route->pending);
    CHECK(map.state().reservations.robots.at("R7") == protected_r7);
    CHECK(map.state().commands.at("R7").latest->feedback.receipt.outcome == traffic::CommandOutcome::Unknown);
    fails_with(map.take_command(r7, 2010ms), MapFailure::AlreadyHandedOff);

    const RobotReply refused{RobotReply::Result::Rejected, 0, "C"};
    receive(map, map.observation("R7")->state, 2020ms);
    CHECK(map.report_command(r7, refused, 2020ms).value() == Handling::Rejected);
    const auto& rows = map.timeline().cycles().back().robots;
    REQUIRE(rows.at("R7").command);
    CHECK(rows.at("R7").command->outcome == Handling::Rejected);
    CHECK(rows.at("R6").command->outcome == Handling::Accepted);
    CHECK(rows.at("R6").command->after_m == 4.);
    const auto& stopped = map.state().reservations.robots.at("R7");
    CHECK_FALSE(stopped.route);
    CHECK(stopped.committed.empty());
    CHECK(stopped.occupancy == protected_r7.occupancy);
    CHECK(map.state().reservations.robots.at("R6") == confirmed_r6);
    CHECK(map.binding("R7"));
    auto settings = fixture::context;
    settings.clock = {fixture::arrival.wall + 20ms, 2020ms};
    const auto work = map.begin(settings, dispatch::Mode::Prepare).value();
    CHECK(work->holds.at("R7") == movement::Hold::Unreconciled);
    REQUIRE(work->inputs.traffic.executions.size() == 1);
    CHECK(work->inputs.traffic.executions.front().id == r6->command->next.id);
    map.finish(work->assess({256}), 2020ms).value();
    CHECK_FALSE(map.command_offers());
}

TEST_CASE("Order timings require the exact handoff, registration, observation epoch and version") {
    PlanningRegistry registry{horizon};
    auto& map = add(registry);
    auto input = fixture::reading();
    input.stamp.registration = "reg6";
    input.stamp.dispatch_tick_us = 1000;
    publish(map, input);
    map.set_access("R6", fixture::available()).value();
    map.set_queue({{request("M", "C")}, {}});
    const auto ticket = reserve_one(map);
    const auto& row = map.timeline().cycles().back().robots.at("R6");
    REQUIRE(row.command);
    CHECK(row.command->id == ticket->command_id);
    metrics::Order sent{"M", ticket->command->next.id.order_id, ticket->command->order_update,
                        input.stamp.session, "reg6", fixture::arrival.wall, 2000};
    map.order_timing("R6", sent);
    CHECK_FALSE(row.command->delivery);
    map.take_command(ticket, 2s).value();
    auto invalid = sent;
    SECTION("different registration") { invalid.registration = "replacement"; }
    SECTION("different update") { ++invalid.update; }
    SECTION("different observation epoch") { ++invalid.session.observation_epoch; }
    SECTION("different dispatch") { invalid.session.dispatch_instance = "restarted"; }
    SECTION("old command") { invalid.queued_us = 999; }
    SECTION("different mission") { invalid.mission = "other"; }
    const auto revision = map.input_revision();
    map.order_timing("R6", invalid);
    CHECK_FALSE(row.command->delivery);
    map.order_timing("R6", sent);
    REQUIRE(row.command->delivery);
    CHECK_FALSE(row.command->delivery->ack_us);
    auto ack = sent;
    ack.ack_us = 3000;
    ack.ack_at = fixture::arrival.wall + 1ms;
    map.order_timing("R6", ack);
    map.order_timing("R6", sent);
    CHECK(row.command->delivery->ack_us == 3000);
    CHECK(map.input_revision() == revision);
    CHECK(map.state().reservations.robots.at("R6").route->pending);
}

TEST_CASE("A fresh State alone or a successful RPC alone cannot confirm a command") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto ticket = reserve_one(map);
    map.take_command(ticket, 2s).value();
    const auto revision = map.input_revision();
    CHECK(map.report_command(ticket, Delivery::Acknowledged, 2s).value() == Handling::AwaitingRobot);
    CHECK(map.report_command(ticket, Delivery::Acknowledged, 2s).value() == Handling::Duplicate);
    const auto waiting = map.traffic_frame();
    CHECK_FALSE(waiting.journeys.at("R6").confirmed);
    CHECK_FALSE(waiting.journeys.at("R6").history.issue->acknowledged_at);
    CHECK(map.input_revision() == revision);
    receive(map, started(map, ticket), 2010ms);
    CHECK(map.state().reservations.robots.at("R6").route->pending);
    CHECK(map.report_command(ticket, accepted, 2010ms).value() == Handling::Accepted);
    const auto after = map.state();
    const auto settled = map.input_revision();
    CHECK(map.report_command(ticket, accepted, 2020ms).value() == Handling::Duplicate);
    const auto snapshot = map.traffic_frame();
    const auto& trace = snapshot.journeys.at("R6");
    REQUIRE(trace.confirmed);
    CHECK_FALSE(trace.pending);
    REQUIRE(trace.history.issue);
    CHECK(trace.history.issue->acknowledged_at == 2010ms);
    CHECK(trace.history.issue->outcome == traffic::CommandOutcome::Accepted);
    fails_with(map.report_command(ticket, rejected, 2020ms), MapFailure::InvalidCommand);
    fails_with(map.report_command(ticket, Delivery::Unknown, 2020ms), MapFailure::InvalidCommand);
    CHECK(map.input_revision() == settled);
    CHECK(map.state() == after);
}

TEST_CASE("A timeout survives a later map cycle and a matching observation resolves it") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto ticket = reserve_one(map);
    map.take_command(ticket, 2s).value();
    CHECK(map.report_command(ticket, Delivery::Unknown, 2s).value() == Handling::Unknown);
    const auto revision = map.input_revision();
    CHECK(map.report_command(ticket, Delivery::Unknown, 2s).value() == Handling::Duplicate);
    CHECK(map.input_revision() == revision);
    const auto next = review(map);
    REQUIRE(next->id() != ticket->checked_on);
    CHECK(map.state().reservations.robots.at("R6").route->pending);
    CHECK(map.report_command(ticket, accepted, 3s).value() == Handling::AwaitingState);
    receive(map, started(map, ticket), 3010ms);
    CHECK(map.state().last_applied == next->id());
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 1);
    CHECK(map.needs_review());
}

TEST_CASE("Cancellation releases only rights which could not have reached the transport") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto ticket = reserve_one(map);
    SECTION("expiry blocks transmission but does not release the route") {
        fails_with(map.take_command(ticket, 2401ms), MapFailure::OutdatedResult);
    }
    SECTION("replacement is staged") {
        map.stage(prepare(updated)).value();
        fails_with(map.take_command(ticket, 2s), MapFailure::OutdatedResult);
    }
    SECTION("losing the inputs invalidates a ticket even if the same map becomes available again") {
        map.set_inputs_available(false);
        fails_with(map.take_command(ticket, 2s), MapFailure::OutdatedResult);
        map.set_inputs_available(true);
        fails_with(map.take_command(ticket, 2s), MapFailure::OutdatedResult);
    }
    SECTION("after handoff a timeout cannot become a cancellation") {
        map.take_command(ticket, 2s).value();
        fails_with(map.report_command(ticket, Delivery::CancelledBeforeSend, 2s), MapFailure::InvalidCommand);
        map.report_command(ticket, Delivery::Unknown, 3s).value();
        fails_with(map.report_command(ticket, Delivery::CancelledBeforeSend, 3s), MapFailure::InvalidCommand);
        CHECK(map.state().reservations.robots.at("R6").route->pending);
        return;
    }
    REQUIRE(map.state().reservations.robots.at("R6").route->pending);
    CHECK(map.report_command(ticket, Delivery::CancelledBeforeSend, 3s).value() == Handling::CancelledBeforeSend);
    CHECK(map.report_command(ticket, Delivery::CancelledBeforeSend, 3s).value() == Handling::Duplicate);
    CHECK_FALSE(map.state().reservations.robots.at("R6").route);
    CHECK(map.state().reservations.robots.at("R6").occupancy);
    CHECK(map.state().commands.at("R6").latest->feedback.receipt.outcome ==
          traffic::CommandOutcome::CancelledBeforeSend);
    fails_with(map.take_command(ticket, 3s), MapFailure::InvalidCommand);
}

TEST_CASE("Mismatched or old evidence never confirms the prepared route") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto ticket = reserve_one(map);
    fails_with(map.report_command(ticket, accepted, 2s), MapFailure::InvalidCommand);
    map.take_command(ticket, 2s).value();
    const auto copy = std::make_shared<const dispatch::Reservation>(*ticket);
    fails_with(map.report_command(copy, accepted, 2s), MapFailure::InvalidCommand);
    auto state = started(map, ticket);
    auto at = 2010ms;
    auto now = 2010ms;
    SECTION("wrong order") { state.facts.order_id = "other"; }
    SECTION("wrong update counter") { ++state.facts.order_update; }
    SECTION("wrong mission") { state.facts.mission_id = "other"; }
    SECTION("other edge") { state.facts.next_edge->id = "bc"; }
    SECTION("old sample arrived late") { at = 1990ms; }
    SECTION("no longer fresh") { now = 2600ms; }
    receive(map, std::move(state), at);
    CHECK(map.report_command(ticket, accepted, now).value() == Handling::AwaitingState);
    const RobotReply wrong_visit{RobotReply::Result::Accepted, 1, "A"};
    fails_with(map.report_command(ticket, wrong_visit, now), MapFailure::InvalidCommand);
    CHECK(map.state().reservations.robots.at("R6").route->pending);
}

TEST_CASE("A passage is admitted only inside base and used only after confirmed progress") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto ticket = reserve_one(map);
    map.take_command(ticket, 2s).value();
    const auto& id = ticket->command->next.id;
    const traffic::PassageKey lane{"M", {"R6", 1, true, "ab"}};
    const traffic::PassageKey outside{"M", {"R6", 2, true, "bc"}};
    const traffic::PassageKey waiter{"N", {"R7", 1, true, "ba"}};
    traffic::PlanningResult result{ticket->checked_on, {}};
    auto& proposal = result.proposals.emplace_back();
    const auto reason = traffic::QueueReason::Mission;
    proposal.queue = {{lane, waiter, reason, true, true}, {lane, waiter, reason, true, true},
                      {outside, waiter, reason, true, true}};
    auto& plan = result.plans.emplace_back();
    plan.robot_id = "R6";
    plan.request_id = "M";
    plan.edges = {"ab", "bc"};
    plan.base_end = 1;
    auto installed = *map.state().last_feedback;
    dispatch::admit_passages(installed, result);
    REQUIRE(installed.passages.size() == 1);
    CHECK(installed.passages.front() == traffic::PassageReceipt{lane, "c6", traffic::PassageOutcome::Admitted});

    receive(map, started(map, ticket), 2010ms);
    REQUIRE(map.report_command(ticket, accepted, 2010ms).value() == Handling::Accepted);
    auto prior = map.state();
    prior.queue[waiter].admitted.emplace(lane, "c6");
    auto& motion = result.motion.emplace_back();
    motion.execution = id;
    motion.accepted.emplace().execution = id;
    CHECK(dispatch::unissued(result, prior).passages.empty());
    motion.accepted->visit = 1;
    const auto used = dispatch::unissued(result, prior);
    REQUIRE(used.passages.size() == 1);
    CHECK(used.passages.front() == traffic::PassageReceipt{lane, "c6", traffic::PassageOutcome::Used});
    motion.execution.order_id = "different";
    CHECK(dispatch::unissued(result, prior).passages.empty());
}

TEST_CASE("An unconfirmed rejection cannot remove a possible start at a different location") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto ticket = reserve_one(map);
    map.take_command(ticket, 2s, 2).value();
    fails_with(map.report_command(ticket, rejected, 2s), MapFailure::InvalidCommand);
    auto response = rejected;
    response.add_attempt = 2;
    auto state = map.observation("R6")->state;
    state.facts.position.x = 2.;
    receive(map, state, 2010ms);
    CHECK(map.report_command(ticket, response, 2010ms).value() == Handling::AwaitingState);
    CHECK(map.state().reservations.robots.at("R6").route->pending);
    auto parked = map.observation("R6")->state;
    parked.facts.position.x = 0.;
    receive(map, parked, 2020ms);
    CHECK_FALSE(map.state().reservations.robots.at("R6").route);
}

TEST_CASE("A worker started before a delivery result cannot undo it") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    const auto ticket = reserve_one(map);
    map.take_command(ticket, 2s).value();
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    auto earlier = work->assess({256});
    map.report_command(ticket, Delivery::Unknown, 2s).value();
    fails_with(map.finish(std::move(earlier), 2s), MapFailure::OutdatedResult);
    CHECK_FALSE(map.needs_validation());
    CHECK_FALSE(map.command_offers());
    CHECK(map.state().commands.at("R6").latest->feedback.receipt.outcome == traffic::CommandOutcome::Unknown);
}

} // namespace
} // namespace fleet_control::planning::assignment_test
