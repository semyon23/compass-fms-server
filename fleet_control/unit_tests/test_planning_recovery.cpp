#include "RecoveryFixture.hpp"

namespace fleet_control::planning::assignment_test {
namespace {

using namespace recovery_fixture;

TEST_CASE("A restart restores the binding and live visit from the durable Add and scoped read") {
    Trip trip;
    const auto query = dispatch::checkpoint_request("M");
    CHECK(query.include_route_proof());
    CHECK(query.mission_id() == "M");
    auto& map = trip.restored;
    map.set_queue({{trip.job}, {}});
    trip.verify(map, Cause::Restart);
    REQUIRE(map.binding("R6"));
    CHECK(map.binding("R6")->mission.mission_id == "M");
    CHECK(map.state().observations.at("R6").visit == 1);
    CHECK(map.state().commands.at("R6").ids.contains("start"));
    CHECK_FALSE(trip.review_for(map));
    map.set_access("R6", fixture::available()).value();
    const auto offers = trip.review_for(map);
    REQUIRE(offers);
    CHECK(offers->commands.at("R6")->previous_end() == 1);
    CHECK(offers->commands.at("R6")->next.base_end == 2);
    CHECK_FALSE(map.needs_assignment());
}

TEST_CASE("An advancing State after recovery needs fresh Dispatch progress before extension") {
    Trip trip;
    auto& map = trip.restored;
    const auto at_b = trip.state;
    const auto advanced = trip.live;
    *trip.live.mutable_status() = trip.cp.status();
    auto& facts = trip.state.facts;
    facts.node_id = "A";
    facts.node_sequence = 0;
    facts.position.x = 0.;
    facts.extension_requested = false;
    facts.route_pending = true;
    facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    trip.verify(map, Cause::Restart);
    map.set_access("R6", fixture::available()).value();
    CHECK_FALSE(map.needs_progress_read("R6"));
    trip.settings.clock.wall += 10ms;
    trip.settings.clock.elapsed += 10ms;
    auto next = at_b;
    ++next.stamp.header_id;
    next.stamp.received_at = trip.settings.clock.wall;
    REQUIRE(map.observe(next, trip.settings.clock, 500ms));
    REQUIRE(map.needs_progress_read("R6"));
    CHECK_FALSE(trip.review_for(map));
    CHECK_FALSE(dispatch::synchronize_step(map, trip.live, trip.rows, trip.settings.clock.elapsed, 500ms));
    CHECK(map.needs_progress_read("R6"));
    REQUIRE(dispatch::synchronize_step(map, advanced, trip.rows, trip.settings.clock.elapsed, 500ms));
    CHECK_FALSE(map.needs_progress_read("R6"));
    const auto offers = trip.review_for(map);
    REQUIRE(offers);
    CHECK(offers->commands.at("R6")->next.base_end == 2);
}

TEST_CASE("A lost Add reply is settled on the map only after the core accepts the new State") {
    Trip trip;
    auto& map = trip.sending;
    map.report_command(trip.sent, dispatch::Delivery::Unknown, 2s).value();
    const auto loss = map.interrupt("R6", "dispatch-1", 2010ms, Cause::LinkLost).value();
    auto evidence = trip.recover(map, loss).value();
    map.stage_recovery(loss, std::move(evidence), trip.settings.clock, 500ms).value();
    REQUIRE(map.state().reservations.robots.at("R6").route->pending);
    const auto work = map.begin(trip.settings).value();
    REQUIRE(map.state().reservations.robots.at("R6").route->pending);
    map.finish(work->assess({256}), 2020ms).value();
    CHECK_FALSE(map.state().reservations.robots.at("R6").route->pending);
    CHECK(map.state().observations.at("R6").visit == 1);
    CHECK_FALSE(map.report_command(trip.sent, dispatch::Delivery::Acknowledged, 2020ms));
}

TEST_CASE("A contradictory durable or live proof leaves the cold map protected") {
    Trip trip;
    auto& map = trip.restored;
    const auto loss = map.interrupt("R6", "dispatch-1", 2010ms, Cause::Restart).value();
    SECTION("missing command") { trip.rows.clear(); }
    SECTION("duplicate command") { auto duplicate = trip.rows.front(); trip.rows.push_back(duplicate); }
    SECTION("closed record") { trip.rows.front().set_resolved(true); }
    SECTION("invalid metadata") { trip.rows.front().mutable_command()->set_recovery_json("{}"); }
    SECTION("unknown format") { trip.rows.front().mutable_command()->set_recovery_version(2); }
    SECTION("wrong map") { trip.rows.front().mutable_command()->set_map_version(8); }
    SECTION("uncertain") { trip.cp.set_kind(Checkpoint::UNCERTAIN); }
    SECTION("different Add") { trip.cp.set_accepted_add("bad"); }
    SECTION("wrong step") { trip.cp.set_grant_step("s1"); }
    SECTION("wrong update") { trip.cp.set_grant_update(2); }
    SECTION("missing attempt zero") { trip.cp.clear_add_attempt(); }
    SECTION("wrong attempt") { trip.live.set_add_attempt(1); }
    SECTION("unpublished") { trip.live.set_unpublished_revision(1); }
    SECTION("stale instance") { trip.live.set_instance_id("old"); }
    SECTION("changed route") { trip.live.mutable_mission()->mutable_nodes(0)->mutable_move()->set_released_nodes(3); }
    SECTION("inventory loading") { trip.inventory.set_state(Inventory::LOADING); }
    SECTION("robot restricted") { trip.inventory.mutable_live_restrictions()->add_robots("R6"); }
    SECTION("wrong target") { trip.job = request("M", "B"); }
    CHECK_FALSE(trip.recover(map, loss));
    CHECK(map.state().reservations.robots.at("R6").unbounded);
    CHECK_FALSE(map.observation("R6"));
}

TEST_CASE("A checkpoint and live mission cannot substitute for matching robot evidence") {
    Trip trip;
    auto& map = trip.restored;
    const auto loss = map.interrupt("R6", "dispatch-1", 2010ms, Cause::Restart).value();
    SECTION("wrong order") { trip.state.facts.order_id = "other"; }
    SECTION("wrong order update") { trip.state.facts.order_update = 1; }
    SECTION("same node and different visit") { trip.state.facts.node_sequence = 4; }
    SECTION("outside the boundary") { trip.state.facts.position.x = 5.; }
    SECTION("edge beyond the base") { trip.state.facts.next_edge = snapshots::ReleasedEdge{"bc", 3}; }
    auto proof = trip.recover(map, loss).value();
    CHECK_FALSE(map.stage_recovery(loss, std::move(proof), trip.settings.clock, 500ms));
    CHECK(map.recovering("R6"));
    CHECK(map.state().reservations.robots.at("R6").unbounded);
}

TEST_CASE("An unknown extension reserves B to C and prevents a duplicate send") {
    Trip trip;
    trip.extend();
    bool scoped = true;
    SECTION("checkpoint still describes the previous grant") { std::ranges::reverse(trip.rows); }
    SECTION("saved extension still awaits the robot") {
        trip.saved_update();
        scoped = false;
    }
    auto& map = trip.restored;
    trip.verify(map, Cause::Restart, scoped);
    const auto& route = map.state().reservations.robots.at("R6").route;
    REQUIRE(route);
    CHECK(route->base_end == 1);
    REQUIRE(route->pending);
    CHECK(route->pending->command_id == "extend");
    CHECK(route->pending->end_visit == 2);
    CHECK(route->edges == std::vector<std::string>{"ab", "bc"});
    CHECK_FALSE(trip.review_for(map));
    CHECK(map.state().reservations.robots.at("R6").route->pending);
}

TEST_CASE("A later verified receipt settles exactly the pending update without another extension") {
    Trip trip;
    trip.extend();
    auto& map = trip.restored;
    trip.verify(map, Cause::Restart);
    REQUIRE(map.state().reservations.robots.at("R6").route->pending);
    auto& progress = trip.saved_update();
    progress.set_confirmed_revision(1);
    progress.set_waiting_for_release(false);
    *trip.live.mutable_mission() = trip.cp.executed_mission();
    *trip.live.mutable_status() = trip.cp.status();
    ++trip.state.stamp.header_id;
    trip.state.facts.order_update = 1;
    trip.state.facts.extension_requested = false;
    trip.state.facts.next_edge = snapshots::ReleasedEdge{"bc", 3};
    trip.verify(map, Cause::Recheck);
    const auto& route = map.state().reservations.robots.at("R6").route;
    REQUIRE(route);
    CHECK_FALSE(route->pending);
    CHECK(route->base_end == 2);
    CHECK(route->execution.revision == 1);
    CHECK_FALSE(trip.review_for(map));
}

TEST_CASE("An explicit update rejection retains the old order and the original released boundary") {
    Trip trip;
    trip.extend();
    trip.saved_update().set_update_rejected("ORDER_UPDATE_ERROR");
    auto& map = trip.restored;
    trip.verify(map, Cause::Restart, false);
    const auto& route = map.state().reservations.robots.at("R6").route;
    REQUIRE(route);
    CHECK(route->base_end == 1);
    CHECK_FALSE(route->pending);
    CHECK(route->execution.revision == 0);
    CHECK(map.state().commands.at("R6").ids.contains("extend"));
    CHECK_FALSE(trip.review_for(map));
}

TEST_CASE("A durable terminal result plus a stopped State closes the route after restart") {
    Trip trip;
    trip.extend();
    SECTION("completed at destination") { trip.terminal(true); }
    SECTION("cancelled at an earlier confirmed node") { trip.terminal(false); }
    auto& map = trip.restored;
    trip.verify(map, Cause::Restart, false);
    const auto& protected_robot = map.state().reservations.robots.at("R6");
    CHECK_FALSE(protected_robot.route);
    REQUIRE(protected_robot.occupancy);
    CHECK(protected_robot.occupancy->confirmed);
    REQUIRE(map.binding("R6"));
    const auto close = dispatch::closure_request(map, "R6").value();
    CHECK(close.mission_id() == "M");
    CHECK(close.dispatch_final_version() == trip.cp.checkpoint_version());
    CHECK(close.command_ids_size() == 2);
    CHECK(std::ranges::contains(close.command_ids(), "start"));
    CHECK(std::ranges::contains(close.command_ids(), "extend"));
    map.release_assignment("R6", map.binding("R6")->source).value();
    CHECK_FALSE(map.binding("R6"));
    CHECK_FALSE(dispatch::closure_request(map, "R6"));
}

TEST_CASE("A confirmed cancellation at the end of base supersedes a pending release request") {
    Trip trip;
    auto& status = *trip.cp.mutable_status();
    status.clear_current_node_id();
    status.set_state(api::MISSION_STATE_CANCELED);
    status.mutable_steps(0)->set_state(api::STEP_STATE_CANCELED);
    auto& progress = *status.mutable_steps(0)->mutable_move();
    progress = trip.live.status().steps(0).move();
    progress.set_base_requested(true);
    trip.cp.set_kind(Checkpoint::CONFIRMED_TERMINAL);
    trip.inventory.clear_blocked_robots();
    trip.inventory.clear_missions();
    trip.state.facts.idle = true;
    trip.state.facts.mission_id.clear();
    trip.state.facts.extension_requested = false;
    auto& map = trip.restored;
    const auto ticket = map.interrupt("R6", "dispatch-1", 2010ms, Cause::Restart).value();
    SECTION("a stopped State confirms the cancelled visit") {
        auto evidence = trip.recover(map, ticket, false);
        REQUIRE(evidence);
        REQUIRE(map.stage_recovery(ticket, std::move(*evidence), trip.settings.clock, 500ms));
        trip.review_for(map);
        REQUIRE(map.recovered_completion("R6"));
        CHECK(map.recovered_completion("R6")->status == recovery::Status::Cancelled);
    }
    SECTION("still driving") {
        trip.state.facts.driving = true;
        auto evidence = trip.recover(map, ticket, false);
        REQUIRE(evidence);
        CHECK_FALSE(map.stage_recovery(ticket, std::move(*evidence), trip.settings.clock, 500ms));
    }
    SECTION("inconsistent boundary") {
        progress.set_last_node_index(0);
        progress.set_last_node_id("A");
        CHECK_FALSE(trip.recover(map, ticket, false));
    }
}

TEST_CASE("A terminal checkpoint alone cannot clear the robot footprint") {
    Trip trip;
    trip.extend();
    trip.terminal(true);
    auto& map = trip.restored;
    const auto ticket = map.interrupt("R6", "dispatch-1", 2010ms, Cause::Restart).value();
    SECTION("still moving") { trip.state.facts.driving = true; }
    SECTION("reported a previous visit") { trip.state.facts.node_sequence = 2; }
    SECTION("another order") { trip.state.facts.order_id = "M-s1"; }
    auto proof = trip.recover(map, ticket, false).value();
    CHECK_FALSE(map.stage_recovery(ticket, std::move(proof), trip.settings.clock, 500ms));
    CHECK_FALSE(dispatch::closure_request(map, "R6"));
    CHECK(map.state().reservations.robots.at("R6").unbounded);
}

TEST_CASE("Absence of an order requires both the open journal and the Dispatch inventory") {
    Trip trip;
    auto& map = trip.restored;
    const auto ticket = map.interrupt("R6", "dispatch-1", 2010ms, Cause::Restart).value();
    auto state = fixture::reading();
    state.stamp.received_at = trip.settings.clock.wall;
    CHECK_FALSE(dispatch::recover_parked(ticket, {trip.inventory, {}}, state));
    trip.inventory.clear_missions();
    trip.inventory.clear_blocked_robots();
    CHECK_FALSE(dispatch::recover_parked(ticket, {trip.inventory, trip.rows}, state));
    auto evidence = dispatch::recover_parked(ticket, {trip.inventory, {}}, state).value();
    map.stage_recovery(ticket, std::move(evidence), trip.settings.clock, 500ms).value();
    CHECK_FALSE(trip.review_for(map));
    CHECK(map.state().unreconciled.empty());
}

} // namespace
} // namespace fleet_control::planning::assignment_test
