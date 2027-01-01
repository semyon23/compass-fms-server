#pragma once

#include "fleet/ExecutionRecovery.hpp"
#include "planning/tests/AssignmentFixture.hpp"

#include <algorithm>
#include <array>
#include <utility>
#include <vector>

namespace fleet_control::planning::assignment_test {
namespace recovery_fixture {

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

} // namespace recovery_fixture
} // namespace fleet_control::planning::assignment_test
