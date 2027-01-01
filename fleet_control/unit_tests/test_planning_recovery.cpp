#include "fleet/ExecutionRecovery.hpp"
#include "planning/tests/AssignmentFixture.hpp"

#include <algorithm>
#include <array>
#include <utility>
#include <vector>

namespace fleet_control::planning::assignment_test {
namespace {

namespace wire = fms::dispatch::v1;
namespace db = fms::database::v1;
namespace api = fms::v1;
using Checkpoint = api::GetExecutionCheckpointResponse;
using Inventory = wire::GetRecoveryInventoryResponse;
using dispatch::PreparedRequest;
using recovery::Cause;

struct Trip {
    PlanningRegistry source{traffic::BaseHorizon{3., 2.}};
    MapPlanningContext& sending = add(source);
    PlanningRegistry restarted{traffic::BaseHorizon{3., 2.}};
    MapPlanningContext& restored = add(restarted);
    mission::MissionRequest job = request("M", "C");
    snapshots::SnapshotContext settings = fixture::context;
    snapshots::LiveState state = fixture::reading(1);
    std::vector<db::StoredControlCommand> rows;
    Checkpoint cp;
    Inventory inventory;
    wire::GetMissionResponse live;
    dispatch::Ticket sent;

    Trip() {
        park(sending);
        sending.set_queue({{job}, {}});
        bind_selected(sending);
        const auto offers = review_for(sending);
        auto prepared = PreparedRequest::start(*offers, "R6").value();
        auto message = record(sending, *offers, prepared, "start");
        const auto& add = std::get<wire::AddMissionRequest>(message);
        cp.set_accepted_add(add.SerializeAsString());
        cp.set_mission_id("M");
        cp.set_robot_id("R6");
        cp.set_checkpoint_version(6);
        cp.set_add_attempt(0);
        cp.set_kind(Checkpoint::ACTIVE);
        cp.set_grant_step("s0");
        cp.set_grant_order("M-s0");
        cp.set_grant_update(0);
        *cp.mutable_executed_mission() = add.mission();
        auto* status = cp.mutable_status();
        status->set_robot_id("R6");
        status->set_mission_id("M");
        status->set_current_node_id("s0");
        status->set_state(api::MISSION_STATE_RUNNING);
        auto* step = status->add_steps();
        step->set_node_id("s0");
        step->set_state(api::STEP_STATE_RUNNING);
        step->set_attempts(1);
        auto* progress = step->mutable_move();
        progress->set_last_node_id("A");
        progress->set_released_nodes(2);
        progress->set_total_nodes(3);
        inventory.set_instance_id("dispatch-1");
        inventory.set_revision(2);
        inventory.set_state(Inventory::READY);
        inventory.add_robots("R6");
        inventory.add_blocked_robots("R6");
        inventory.mutable_live_restrictions();
        auto* mission = inventory.add_missions();
        mission->set_mission_id("M");
        mission->set_robot_id("R6");
        mission->set_add_attempt(0);
        live.set_instance_id("dispatch-1");
        live.set_add_attempt(0);
        *live.mutable_mission() = cp.executed_mission();
        *live.mutable_status() = cp.status();
        auto* observed = live.mutable_status()->mutable_steps(0)->mutable_move();
        observed->set_last_node_id("B");
        observed->set_last_node_index(1);
        observed->set_waiting_for_release(true);
        settings.clock.elapsed += 20ms;
        settings.clock.wall += 20ms;
        state.stamp.session.observation_epoch = 4;
        state.stamp.received_at = settings.clock.wall;
        state.facts.idle = false;
        state.facts.mission_id = "M";
        state.facts.order_id = "M-s0";
        state.facts.node_id = "B";
        state.facts.node_sequence = 2;
        state.facts.position.x = 4.;
        state.facts.extension_requested = true;
    }

    std::shared_ptr<const dispatch::Offers> review_for(MapPlanningContext& map) const {
        const auto work = map.begin(settings, dispatch::Mode::Prepare).value();
        map.finish(work->assess({256}), settings.clock.elapsed).value();
        return map.command_offers();
    }

    dispatch::Request record(MapPlanningContext& map, const dispatch::Offers& offers,
                             PreparedRequest& prepared, const std::string& id) {
        const std::array selection{dispatch::Selection{"R6", id}};
        sent = map.install_commands(offers, selection, settings.clock.elapsed).value().front();
        *rows.emplace_back().mutable_command() = prepared.journal(sent).value();
        return prepared.take(map, sent, rows.back(), settings.clock.elapsed).value();
    }

    auto recover(MapPlanningContext& map, const recovery::Ticket& ticket, bool scoped = true) const {
        return dispatch::recover_execution(ticket, {inventory, rows}, state, map.environment(), job,
                                           cp, scoped ? &live : nullptr);
    }

    void verify(MapPlanningContext& map, Cause cause, bool scoped = true) {
        const auto ticket = map.interrupt("R6", "dispatch-1", settings.clock.elapsed, cause).value();
        auto evidence = recover(map, ticket, scoped).value();
        map.stage_recovery(ticket, std::move(evidence), settings.clock, settings.state_timeout).value();
        CHECK_FALSE(review_for(map));
        REQUIRE_FALSE(map.recovering("R6"));
    }

    void extend() {
        verify(sending, Cause::LinkLost);
        const auto offers = review_for(sending);
        REQUIRE(offers);
        auto update = PreparedRequest::update(*offers, "R6", live, 0).value();
        const auto message = record(sending, *offers, update, "extend");
        REQUIRE(std::get<wire::ExtendMissionRequest>(message).released_nodes() == 3);
    }

    api::MoveProgress& saved_update() {
        cp.set_checkpoint_version(7);
        cp.set_grant_update(1);
        cp.mutable_executed_mission()->mutable_nodes(0)->mutable_move()->set_released_nodes(3);
        *cp.mutable_status() = live.status();
        auto* progress = cp.mutable_status()->mutable_steps(0)->mutable_move();
        progress->set_revision(1);
        progress->set_released_nodes(3);
        return *progress;
    }

    void terminal(bool complete) {
        auto& progress = saved_update();
        progress.set_confirmed_revision(1);
        progress.set_waiting_for_release(false);
        progress.set_last_node_id(complete ? "C" : "B");
        progress.set_last_node_index(complete ? 2 : 1);
        cp.set_kind(Checkpoint::CONFIRMED_TERMINAL);
        auto* status = cp.mutable_status();
        status->clear_current_node_id();
        status->set_state(complete ? api::MISSION_STATE_COMPLETED : api::MISSION_STATE_CANCELED);
        status->mutable_steps(0)->set_state(complete ? api::STEP_STATE_COMPLETED : api::STEP_STATE_CANCELED);
        inventory.clear_blocked_robots();
        inventory.clear_missions();
        state.facts.idle = true;
        state.facts.mission_id.clear();
        state.facts.order_update = 1;
        state.facts.node_id = progress.last_node_id();
        state.facts.node_sequence = progress.last_node_index() * 2;
        state.facts.position.x = complete ? 8. : 4.;
        state.facts.extension_requested = false;
    }
};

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
