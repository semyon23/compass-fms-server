#include "DispatchDouble.hpp"

#include <google/protobuf/util/time_util.h>

#include <stdexcept>

namespace fleet_control::planning::scenarios {

api::MoveProgress& DispatchDouble::progress() {
    return *live_.mutable_status()->mutable_steps(0)->mutable_move();
}

void DispatchDouble::save(Checkpoint::Kind kind) {
    saved_.set_kind(kind);
    saved_.set_checkpoint_version(saved_.checkpoint_version() + 1);
    *saved_.mutable_executed_mission() = live_.mission();
    *saved_.mutable_status() = live_.status();
}

wire::AddMissionResponse DispatchDouble::accept(const wire::AddMissionRequest& request) {
    const auto& job = request.mission();
    if (live_.has_mission() || job.robot_id() != "R6" || job.mission_id() != "M" ||
        job.nodes_size() != 1 || job.nodes(0).id() != "s0")
        throw std::logic_error("Unexpected or duplicate AddMission");

    const auto& route = job.nodes(0).move();
    if (route.nodes_size() != 4 || route.edges_size() != 3 || route.released_nodes() != 3 ||
        route.nodes(0).node_id() != "A" || route.nodes(1).node_id() != "X" ||
        route.nodes(2).node_id() != "B" || route.nodes(3).node_id() != "C" ||
        route.edges(0).edge_id() != "ax" || route.edges(1).edge_id() != "xb" || route.edges(2).edge_id() != "bc")
        throw std::logic_error("Expected A-X-B-C with only A-X-B released");

    live_.set_instance_id("dispatch-1");
    live_.set_add_attempt(request.attempt());
    *live_.mutable_mission() = job;
    auto* status = live_.mutable_status();
    status->set_robot_id(job.robot_id());
    status->set_mission_id(job.mission_id());
    status->set_current_node_id(job.nodes(0).id());
    status->set_state(api::MISSION_STATE_RUNNING);
    status->mutable_started_at()->set_seconds(21);
    auto* step = status->add_steps();
    step->set_node_id(status->current_node_id());
    step->set_state(api::STEP_STATE_RUNNING);
    step->set_attempts(1);
    *step->mutable_started_at() = status->started_at();
    wire::AddMissionResponse reply;
    *reply.mutable_status() = *status;

    auto& move = progress();
    move.set_last_node_id("A");
    move.set_released_nodes(route.released_nodes());
    move.set_total_nodes(route.nodes_size());
    saved_.set_mission_id(job.mission_id());
    saved_.set_robot_id(job.robot_id());
    saved_.set_add_attempt(request.attempt());
    saved_.set_accepted_add(request.SerializeAsString());
    saved_.set_grant_step(step->node_id());
    saved_.set_grant_order(job.mission_id() + "-" + step->node_id());
    saved_.set_grant_update(0);
    save(Checkpoint::ACTIVE);
    return reply;
}

void DispatchDouble::arrive(std::uint32_t visit) {
    auto& move = progress();
    if (visit >= move.released_nodes() || visit < move.last_node_index())
        throw std::logic_error("Arrival outside the released route");
    move.set_last_node_index(visit);
    move.set_last_node_id(live_.mission().nodes(0).move().nodes(visit).node_id());
    move.set_waiting_for_release(visit + 1 == move.released_nodes() && move.released_nodes() < move.total_nodes());
}

void DispatchDouble::arrive_at_x() { arrive(1); }
void DispatchDouble::arrive_at_b() { arrive(2); }

wire::ExtendMissionResponse DispatchDouble::accept(const wire::ExtendMissionRequest& request) {
    auto& move = progress();
    if (move.released_nodes() != 3 || request.mission_id() != live_.mission().mission_id() ||
        request.move_node_id() != saved_.grant_step() || request.has_replace_tail() ||
        request.revision() != move.revision() + 1 || request.released_nodes() != 4)
        throw std::logic_error("Expected one extension from B to C");

    live_.mutable_mission()->mutable_nodes(0)->mutable_move()->set_released_nodes(request.released_nodes());
    move.set_revision(request.revision());
    move.set_released_nodes(request.released_nodes());
    saved_.set_grant_update(saved_.grant_update() + 1);
    save(Checkpoint::ACTIVE);
    wire::ExtendMissionResponse reply;
    *reply.mutable_progress() = move;
    return reply;
}

void DispatchDouble::confirm_extension() {
    auto& move = progress();
    move.set_confirmed_revision(move.revision());
    move.set_waiting_for_release(false);
    save(Checkpoint::ACTIVE);
}

void DispatchDouble::accept(const wire::CancelMissionRequest& request) {
    if (request.mission_id() != saved_.mission_id() || live_.status().state() != api::MISSION_STATE_RUNNING)
        throw std::logic_error("Unexpected cancellation");
    live_.mutable_status()->set_state(api::MISSION_STATE_CANCELING);
}

void DispatchDouble::finish() {
    auto* status = live_.mutable_status();
    const bool cancelled = status->state() == api::MISSION_STATE_CANCELING;
    auto& move = progress();
    if (!cancelled) {
        if (move.released_nodes() != move.total_nodes() || move.confirmed_revision() != move.revision())
            throw std::logic_error("Robot cannot reach C without a confirmed extension");
        arrive(3);
    }
    move.set_waiting_for_release(false);
    status->clear_current_node_id();
    status->mutable_finished_at()->set_seconds(30);
    *status->mutable_steps(0)->mutable_finished_at() = status->finished_at();
    status->set_state(cancelled ? api::MISSION_STATE_CANCELED : api::MISSION_STATE_COMPLETED);
    status->mutable_steps(0)->set_state(cancelled ? api::STEP_STATE_CANCELED : api::STEP_STATE_COMPLETED);
    save(Checkpoint::CONFIRMED_TERMINAL);
}

DispatchDouble::Inventory DispatchDouble::inventory() const {
    Inventory inventory;
    inventory.set_instance_id(live_.instance_id());
    inventory.set_revision(saved_.checkpoint_version());
    inventory.set_state(Inventory::READY);
    inventory.add_robots(saved_.robot_id());
    inventory.mutable_live_restrictions();
    if (saved_.kind() == Checkpoint::ACTIVE) {
        inventory.add_blocked_robots(saved_.robot_id());
        auto* entry = inventory.add_missions();
        entry->set_mission_id(saved_.mission_id());
        entry->set_robot_id(saved_.robot_id());
        entry->set_add_attempt(saved_.add_attempt());
    }
    return inventory;
}

void DispatchDouble::reconnect() {
    ++epoch_;
    header_ = 0;
}

api::RobotStatus DispatchDouble::sample(std::chrono::milliseconds received_at) {
    using google::protobuf::util::TimeUtil;
    api::RobotStatus status;
    status.set_robot_id("R6");
    *status.mutable_factsheet_received_at() = TimeUtil::MillisecondsToTimestamp(passport_.count());
    *status.mutable_last_state_at() = TimeUtil::MillisecondsToTimestamp(received_at.count());
    status.set_localized(true);
    status.mutable_power()->set_state_of_charge(80.);
    status.set_loads_observed(true);
    status.set_connection(api::CONNECTION_STATE_ONLINE);
    status.set_operating_mode(api::OPERATING_MODE_AUTOMATIC);
    status.mutable_safety()->set_emergency_stop(api::EMERGENCY_STOP_NONE);
    status.mutable_pose()->set_map_id("floor");
    status.set_last_node_id("A");
    auto* order = status.mutable_observed_order();
    order->set_idle(true);
    auto* sample = order->mutable_sample();
    sample->set_observation_epoch(epoch_);
    sample->set_header_id(++header_);
    *sample->mutable_factsheet_received_at() = status.factsheet_received_at();
    sample->set_vx(0.);
    sample->set_vy(0.);
    sample->set_omega(0.);
    if (!live_.has_mission()) return status;

    const auto& move = live_.status().steps(0).move();
    status.set_last_node_id(move.last_node_id());
    const auto& route = live_.mission().nodes(0).move();
    status.mutable_pose()->set_x(route.nodes(move.last_node_index()).x());
    order->set_order_id(saved_.grant_order());
    order->set_node_sequence(2 * move.last_node_index());
    order->set_update_id(move.confirmed_revision());
    if (saved_.kind() == Checkpoint::CONFIRMED_TERMINAL) return status;

    status.set_mission_id(saved_.mission_id());
    order->set_idle(false);
    sample->set_new_base_request(move.waiting_for_release());
    if (!move.waiting_for_release()) {
        sample->set_route_pending(true);
        sample->set_next_edge_id(route.edges(move.last_node_index()).edge_id());
        sample->set_next_edge_sequence(order->node_sequence() + 1);
    }
    return status;
}

} // namespace fleet_control::planning::scenarios
