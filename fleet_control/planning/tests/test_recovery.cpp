#include "AssignmentFixture.hpp"

#include <array>
#include <utility>

namespace fleet_control::planning::assignment_test {
namespace {

using recovery::Cause;

snapshots::SnapshotContext after_break(std::chrono::milliseconds delay = 20ms) {
    auto settings = fixture::context;
    settings.clock.elapsed += delay;
    settings.clock.wall += delay;
    return settings;
}

snapshots::LiveState response(std::uint64_t epoch = 4) {
    auto state = fixture::reading(1);
    state.stamp.session.observation_epoch = epoch;
    state.stamp.received_at = after_break().clock.wall;
    return state;
}

recovery::Ticket interrupt(MapPlanningContext& map, Cause cause = Cause::LinkLost) {
    return map.interrupt("R6", "dispatch-1", 2010ms, cause).value();
}

void verify(MapPlanningContext& map) {
    const auto work = map.begin(after_break(), dispatch::Mode::Prepare).value();
    CHECK_FALSE(work->admission);
    CHECK(work->inputs.traffic.movements.empty());
    CHECK(work->inputs.traffic.reconnections.contains("R6"));
    map.finish(work->assess({256}), 2020ms).value();
    CHECK_FALSE(map.command_offers());
}

TEST_CASE("Only a stationary robot without history can receive initial position during recovery") {
    PlanningRegistry registry;
    auto& map = add(registry);
    bool had_occupancy = false;
    SECTION("new registration") {}
    SECTION("robot had a confirmed position before losing its link") {
        park(map);
        review(map);
        had_occupancy = true;
    }
    const auto loss = interrupt(map);
    auto state = response();
    state.stamp.registration = "registered";
    state.facts.node_id.clear();
    state.facts.order_id.clear();
    const auto now = after_break().clock;
    const auto expires = now.wall + 300ms;
    const recovery::Evidence parked{state, recovery::Parked{}};

    CHECK(map.stage_initial_position(loss, parked, now, 500ms, expires) == !had_occupancy);
    CHECK(map.initial_position_ready("R6", state.stamp, now.wall) == !had_occupancy);
    CHECK(map.recovering("R6"));
    CHECK_FALSE(map.can_resume(loss));
    CHECK_FALSE(map.observation("R6"));
    CHECK_FALSE(map.initial_position_ready("R6", state.stamp, expires));

    auto newer = state.stamp;
    ++newer.header_id;
    CHECK_FALSE(map.initial_position_ready("R6", newer, now.wall));
    map.recovery_mismatch(loss);
    CHECK_FALSE(map.initial_position_ready("R6", state.stamp, now.wall));
}

TEST_CASE("A loss fences the running worker before the next map calculation") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    auto worker = map.begin(fixture::context).value();
    const auto loss = interrupt(map);
    CHECK(map.state().last_applied == loss->loss.source);
    CHECK_FALSE(map.observation("R6"));
    CHECK_FALSE(map.state().reservations.robots.at("R6").occupancy->confirmed);
    fails_with(map.finish(worker->assess({256}), 2020ms), MapFailure::OutdatedResult);
    CHECK_FALSE(map.needs_validation());
    CHECK(map.recovering("R6"));
    CHECK(map.state().connection_losses.contains("R6"));
}

TEST_CASE("A reconnect accepts one verified observation even with a reset header counter") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    auto loss = interrupt(map);
    fails_with(map.observe(response(), after_break().clock, 500ms), MapFailure::RecoveryRequired);
    map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms).value();
    CHECK_FALSE(map.observation("R6"));
    verify(map);
    REQUIRE(map.observation("R6"));
    CHECK(map.observation("R6")->sequence == 2);
    CHECK(map.state().reservations.robots.at("R6").occupancy->confirmed);
    CHECK_FALSE(map.recovering("R6"));
    CHECK(map.needs_review());
    auto regular = map.begin(after_break()).value();
    CHECK(regular->inputs.traffic.reconnections.empty());
    map.finish(regular->assess({256}), 2020ms).value();
    CHECK_FALSE(map.needs_review());
}

TEST_CASE("Contradictory execution evidence withdraws a staged recovery before release") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    auto loss = interrupt(map);
    map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms).value();
    REQUIRE(map.recovery_staged(loss));
    map.recovery_mismatch(loss);
    CHECK(map.robot_review("R6").mismatch);
    CHECK_FALSE(map.recovery_staged(loss));
    CHECK(map.recovering("R6"));
    map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms).value();
    verify(map);
    CHECK_FALSE(map.robot_review("R6").mismatch);
}

TEST_CASE("A stale or contradictory reply never clears protection") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    auto loss = interrupt(map);
    auto state = response();
    SECTION("same connection") { state.stamp.session = fixture::session; }
    SECTION("older connection") { state.stamp.session.observation_epoch = 1; }
    SECTION("wrong instance") { state.stamp.session.dispatch_instance = "dispatch-2"; }
    SECTION("wrong map") { state.facts.map_id = "other"; }
    SECTION("another robot") { state.robot.motion.robot_id = "R7"; }
    SECTION("received before the break") { state.stamp.received_at -= 15ms; }
    SECTION("active fault") { state.facts.interrupted = true; }
    SECTION("order still active") { state.facts.mission_id = "M"; }
    SECTION("moving") { state.facts.driving = true; }
    CHECK_FALSE(map.stage_recovery(loss, {state, recovery::Parked{}}, after_break().clock, 500ms));
    CHECK(map.state().connection_losses.contains("R6"));
    CHECK_FALSE(map.observation("R6"));
}

TEST_CASE("The second outage invalidates both the prepared State and its in-flight verification") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    auto first = interrupt(map);
    map.stage_recovery(first, {response(), recovery::Parked{}}, after_break().clock, 500ms).value();
    const auto work = map.begin(after_break()).value();
    auto second = map.interrupt("R6", "dispatch-1", 2020ms, Cause::LinkLost).value();
    const auto interrupted = map.traffic_frame();
    CHECK_FALSE(interrupted.complete);
    CHECK(interrupted.interruptions.at("R6") == second);
    map.recovery_mismatch(first);
    CHECK_FALSE(map.robot_review("R6").mismatch);
    CHECK(map.robot_review("R6").interruption == second);
    CHECK(map.robot_review("R6").protected_execution);
    CHECK(interrupted.interruptions.at("R6")->loss.source.sequence != first->loss.source.sequence);
    fails_with(map.finish(work->assess({256}), 2020ms), MapFailure::OutdatedResult);
    fails_with(map.stage_recovery(first, {response(), recovery::Parked{}}, after_break().clock, 500ms),
               MapFailure::StaleRecovery);
    CHECK_FALSE(map.stage_recovery(second, {response(), recovery::Parked{}}, after_break().clock, 500ms));
    map.stage_recovery(second, {response(5), recovery::Parked{}}, after_break().clock, 500ms).value();
    verify(map);
    CHECK(map.observation("R6")->state.stamp.session.observation_epoch == 5);
    CHECK(map.robot_review("R6").interruption == second);
    CHECK(map.robot_review("R6").verified);
}

TEST_CASE("New information or expiry during verification keeps the last committed protection") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    auto loss = interrupt(map);
    map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms).value();
    auto work = map.begin(after_break()).value();
    SECTION("a later live reading needs reconciliation") {
        auto changed = response();
        ++changed.stamp.header_id;
        fails_with(map.observe(changed, after_break().clock, 500ms), MapFailure::RecoveryRequired);
        fails_with(map.finish(work->assess({256}), 2020ms), MapFailure::OutdatedResult);
        fails_with(map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms),
                   MapFailure::StaleRecovery);
    }
    SECTION("expired during planning") {
        fails_with(map.finish(work->assess({256}), 2521ms), MapFailure::UnverifiedProtection);
    }
    CHECK(map.state().connection_losses.contains("R6"));
    CHECK_FALSE(map.observation("R6"));
}

TEST_CASE("A lost robot keeps its issued route while another lane can receive a command") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = parallel(registry);
    bind_selected(map, 2);
    auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    auto offers = map.command_offers();
    REQUIRE(offers);
    const std::array selected{dispatch::Selection{"R6", "initial"}};
    const auto ticket = map.install_commands(*offers, selected, 2s).value().front();
    map.take_command(ticket, 2s).value();
    const auto protected_path = map.state().reservations.robots.at("R6").route;
    auto loss = interrupt(map);
    fails_with(map.report_command(ticket, dispatch::Delivery::Acknowledged, 2020ms), MapFailure::RecoveryRequired);
    CHECK_FALSE(map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms));
    work = map.begin(after_break(), dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2020ms).value();
    CHECK(map.state().reservations.robots.at("R6").route == protected_path);
    REQUIRE(map.command_offers());
    CHECK(map.command_offers()->commands.contains("R7"));
    CHECK_FALSE(map.command_offers()->commands.contains("R6"));
}

TEST_CASE("Lost history blocks only the affected map and delays a replacement until verification") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = add(registry);
    auto& other = add(registry, {"other", 7, 2});
    const auto loss = interrupt(map, Cause::Restart);
    CHECK(map.state().reservations.robots.at("R6").unbounded);
    CHECK(map.state().unreconciled.contains("R6"));
    CHECK(other.state().unreconciled.empty());
    map.set_queue({{request("M", "B")}, {}});
    fails_with(map.begin_assignment(after_break(), policy), MapFailure::RecoveryRequired);
    map.stage(prepare(updated)).value();
    fails_with(map.begin_replacement(after_break()), MapFailure::RecoveryRequired);
    map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms).value();
    verify(map);
    CHECK(map.can_replace());
    CHECK(map.state().unreconciled.empty());
    CHECK_FALSE(map.state().reservations.robots.at("R6").unbounded);
}

TEST_CASE("A Dispatch restart fences the complete map before processing the first reply") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    const std::array roster{std::string{"R7"}};
    const auto tickets = map.restart("dispatch-2", roster, 2010ms).value();
    REQUIRE(tickets.size() == 2);
    CHECK(map.state().unreconciled.size() == 2);
    CHECK_FALSE(map.observe(response(), after_break().clock, 500ms));
    CHECK_FALSE(map.begin(after_break()));
    auto settings = after_break();
    settings.dispatch_instance = "dispatch-2";
    auto state = response(1);
    state.stamp.session.dispatch_instance = settings.dispatch_instance;
    map.stage_recovery(tickets.at("R6"), {state, recovery::Parked{}}, settings.clock, 500ms).value();
    const auto work = map.begin(settings, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2020ms).value();
    CHECK_FALSE(map.recovering("R6"));
    CHECK(map.recovering("R7"));
    CHECK(map.state().unreconciled.contains("R7"));
    CHECK_FALSE(map.command_offers());
}

TEST_CASE("Overlapping cold occupancy fails the joint check without releasing either robot") {
    PlanningRegistry registry;
    auto& map = add(registry);
    const std::array roster{std::string{"R6"}, std::string{"R7"}};
    const auto tickets = map.restart("dispatch-1", roster, 2010ms).value();
    for (const auto& [id, ticket] : tickets) {
        auto state = response();
        state.robot.motion.robot_id = id;
        state.robot.assignment->robot_id = id;
        map.stage_recovery(ticket, {state, recovery::Parked{}}, after_break().clock, 500ms).value();
    }
    const auto work = map.begin(after_break(), dispatch::Mode::Prepare).value();
    fails_with(map.finish(work->assess({256}), 2020ms), MapFailure::ConflictingProtection);
    CHECK(map.state().unreconciled.size() == 2);
    CHECK_FALSE(map.observation("R6"));
    CHECK_FALSE(map.observation("R7"));
    CHECK_FALSE(map.command_offers());
}

TEST_CASE("A parked proof cannot discard the accepted portion of a moving order") {
    PlanningRegistry registry;
    auto& map = add(registry);
    const auto move = driving(map);
    review(map);
    const auto loss = interrupt(map);
    CHECK_FALSE(map.stage_recovery(loss, {response(), recovery::Parked{}}, after_break().clock, 500ms));
    const auto& route = map.state().reservations.robots.at("R6").route;
    REQUIRE(route);
    CHECK(route->execution == move.issued.id);
    CHECK(route->base_end == 1);
    fails_with(map.confirm_stop(move.issued.id), MapFailure::RecoveryRequired);
}

} // namespace
} // namespace fleet_control::planning::assignment_test
