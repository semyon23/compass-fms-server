#include "fleet/ExecutionRecovery.hpp"

#include "fleet/CommandJournal.hpp"
#include "fleet/DispatchRoute.hpp"

#include <google/protobuf/util/message_differencer.h>

#include <algorithm>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

namespace wire = fms::dispatch::v1;
namespace api = fms::v1;
using Checkpoint = api::GetExecutionCheckpointResponse;
using Inventory = wire::GetRecoveryInventoryResponse;
using google::protobuf::util::MessageDifferencer;
using recovery::Status;
using snapshots::ConfirmedMove;

bool identifies(const recovery::Ticket& ticket, const Inventory& inventory, const snapshots::LiveState& state) {
    if (!ticket || inventory.state() != Inventory::READY || !inventory.revision() ||
        !inventory.has_live_restrictions() || ticket->dispatch_instance != inventory.instance_id() ||
        state.stamp.session.dispatch_instance != inventory.instance_id()) return false;
    const auto& id = ticket->loss.robot_id;
    return state.robot.motion.robot_id == id && state.facts.map_id == ticket->loss.source.environment.map_id &&
           std::ranges::count(inventory.robots(), id) == 1 &&
           !std::ranges::contains(inventory.live_restrictions().robots(), id);
}

bool owns_mission(const Inventory& inventory, const std::string& robot, const std::string& mission,
                  std::uint32_t attempt, bool active) {
    if (std::ranges::contains(inventory.blocked_robots(), robot) != active) return false;
    bool found = false;
    for (const auto& entry : inventory.missions()) {
        if (entry.robot_id() != robot && entry.mission_id() != mission) continue;
        if (found || entry.uncertain() || entry.robot_id() != robot ||
            entry.mission_id() != mission || !entry.has_add_attempt() ||
            entry.add_attempt() != attempt) return false;
        found = true;
    }
    return found == active;
}

// Шаг может смениться между двумя командами Control. Переход подтверждает только полный статус Dispatch.
bool select_report(journal::History& history, const traffic_planning_core::PlanningEnvironment& environment,
                   const api::MissionStatus& status, const std::string& step_id) {
    const auto& mission = history.latest.effective;
    if (status.steps_size() != mission.nodes_size() || step_id.empty()) return false;
    for (int i = 0; i < status.steps_size(); ++i) {
        if (mission.nodes(i).id() != step_id) continue;
        return journal::select_step(history, environment, static_cast<std::size_t>(i), status.steps(i).attempts());
    }
    return false;
}

const api::StepStatus* step_for(const api::MissionStatus& status, const journal::Grant& grant,
                                const journal::History& history) {
    const auto& id = grant.issued.route.id;
    if (status.robot_id() != id.robot_id || status.mission_id() != grant.issued.mission_id ||
        grant.step_index != history.prefix.size() || !route::consistent_steps(grant.effective, status, grant.step_index))
        return nullptr;
    const auto index = static_cast<int>(grant.step_index);
    for (int i = 0; i < index; ++i) {
        const auto& report = status.steps(i);
        const auto& prior = history.prefix.at(i);
        if (report.move().revision() != prior.revision || report.attempts() < prior.minimum_attempt) return nullptr;
    }
    const auto& step = status.steps(index);
    if (!step.has_move() || step.node_id() != id.step_id || step.attempts() != grant.issued.attempt) return nullptr;
    const auto& progress = step.move();
    const auto& path = grant.effective.nodes(index).move();
    if (progress.revision() != id.revision || progress.released_nodes() != path.released_nodes() ||
        progress.total_nodes() != static_cast<std::uint32_t>(path.nodes_size()) ||
        progress.last_node_index() >= progress.released_nodes() ||
        progress.last_node_id() != path.nodes(static_cast<int>(progress.last_node_index())).node_id()) return nullptr;
    return &step;
}

const journal::Grant* checkpoint_grant(const journal::History& history, const Checkpoint& cp) {
    wire::AddMissionRequest accepted;
    if ((cp.kind() != Checkpoint::ACTIVE && cp.kind() != Checkpoint::CONFIRMED_TERMINAL) ||
        !cp.checkpoint_version() || !cp.has_add_attempt() || cp.add_attempt() != history.accepted.attempt() ||
        cp.robot_id() != history.accepted.mission().robot_id() || cp.mission_id() != history.binding.mission.mission_id ||
        !cp.has_grant_update() || !cp.has_status() || !cp.has_executed_mission() ||
        !accepted.ParseFromString(cp.accepted_add()) || !MessageDifferencer::Equals(history.accepted, accepted))
        return nullptr;
    const auto matches = [&](const journal::Grant& grant) {
        const auto& id = grant.issued.route.id;
        return cp.grant_step() == id.step_id && cp.grant_order() == id.order_id &&
               cp.grant_update() == grant.issued.order_update &&
               MessageDifferencer::Equals(cp.executed_mission(), grant.effective);
    };
    if (matches(history.latest)) return &history.latest;
    if (history.previous && matches(*history.previous)) return &*history.previous;
    return nullptr;
}

std::optional<ConfirmedMove> active_move(const journal::History& history, const journal::Grant& grant,
                                         const Checkpoint& cp,
                                         const wire::GetMissionResponse* live, const std::string& instance) {
    if (!live || live->instance_id() != instance || !live->has_add_attempt() ||
        live->add_attempt() != cp.add_attempt() || live->has_unpublished_revision() ||
        !MessageDifferencer::Equals(live->mission(), grant.effective) || !step_for(live->status(), grant, history))
        return {};
    auto move = snapshots::confirm_move(grant.issued, live->status());
    const auto& saved = cp.status().steps(static_cast<int>(grant.step_index)).move();
    if (!move || move->confirmed_visit < saved.last_node_index()) return {};
    return *move;
}

std::optional<Status> terminal(const api::MissionStatus& status, const api::StepStatus& step,
                               const journal::Grant& grant) {
    if (!status.current_node_id().empty() ||
        !step.move().update_rejected().empty() || step.move().revision() != step.move().confirmed_revision()) return {};
    if (status.state() == api::MISSION_STATE_COMPLETED && !step.move().waiting_for_release() &&
        std::cmp_equal(grant.step_index + 1, status.steps_size()) &&
        route::completed(grant.effective.nodes(status.steps_size() - 1).move(), step)) return Status::Completed;
    if (status.state() == api::MISSION_STATE_CANCELED && step.state() == api::STEP_STATE_CANCELED &&
        (!step.move().waiting_for_release() || step.move().last_node_index() + 1 == step.move().released_nodes()))
        return Status::Cancelled;
    return {};
}

ConfirmedMove progress_at(const journal::Grant& grant, const api::MoveProgress& progress) {
    const auto& issued = grant.issued;
    return {issued.route, issued.mission_id, issued.order_update, progress.last_node_index(),
            progress.last_node_id(), progress.waiting_for_release(), issued.attempt};
}

struct Resolution {
    ConfirmedMove move;
    Status status;
};

std::optional<Resolution> resolve(const journal::History& history, const Checkpoint& cp,
                                  const wire::GetMissionResponse* live, const std::string& instance) {
    const auto* grant = checkpoint_grant(history, cp);
    if (!grant) return {};
    const auto* step = step_for(cp.status(), *grant, history);
    if (!step || step->move().last_node_index() < grant->confirmed_before) return {};
    const auto& progress = step->move();
    const bool current = grant == &history.latest;
    if (cp.kind() == Checkpoint::CONFIRMED_TERMINAL) {
        const auto status = terminal(cp.status(), *step, *grant);
        if (live || !current || !status) return {};
        auto move = progress_at(*grant, progress);
        // При отмене Dispatch сохраняет прогресс до cancelOrder. Остановку отдельно подтверждает State.
        if (*status == Status::Cancelled) move.waiting_for_release = false;
        return Resolution{std::move(move), *status};
    }
    if (history.cancellation || cp.status().state() != api::MISSION_STATE_RUNNING ||
        cp.status().current_node_id() != grant->issued.route.id.step_id || step->state() != api::STEP_STATE_RUNNING)
        return {};

    ConfirmedMove move;
    if (progress.confirmed_revision() == progress.revision()) {
        if (!progress.update_rejected().empty()) return {};
        auto confirmed = active_move(history, *grant, cp, live, instance);
        if (!confirmed) return {};
        if (current) return Resolution{std::move(*confirmed), Status::Active};
        move = std::move(*confirmed);
    } else {
        if (!current || !history.previous ||
            progress.confirmed_revision() != history.previous->issued.route.id.revision ||
            progress.last_node_index() > history.previous->issued.route.base_end) return {};
        if (live) {
            if (!progress.update_rejected().empty()) return {};
            auto confirmed = active_move(history, *grant, cp, live, instance);
            if (!confirmed) return {};
            return Resolution{std::move(*confirmed), Status::Active};
        }
        // Без подтверждения нового пути сохраняем предыдущую границу и защищаем продление.
        move = progress_at(*history.previous, progress);
        if (!progress.update_rejected().empty()) return Resolution{std::move(move), Status::RejectedUpdate};
    }
    // Последнее намерение могло дойти до робота. Разрешена только защита пути до выяснения исхода.
    if (move.confirmed_visit < history.latest.confirmed_before) return {};
    const auto& possible = history.latest.issued.route;
    move.issued.edges = possible.edges;
    move.issued.station_visits = possible.station_visits;
    move.issued.pending_extension = traffic_planning_core::PendingExtension{history.latest.command_id, possible.base_end};
    return Resolution{std::move(move), Status::PendingUpdate};
}

} // namespace

bool confirms_active(const Inventory& inventory, const std::string& robot, const std::string& mission,
                     std::uint32_t attempt) {
    return inventory.state() == Inventory::READY && inventory.revision() && inventory.has_live_restrictions() &&
           std::ranges::count(inventory.robots(), robot) == 1 &&
           !std::ranges::contains(inventory.live_restrictions().robots(), robot) &&
           owns_mission(inventory, robot, mission, attempt, true);
}

std::expected<void, Issue>
synchronize_step(MapPlanningContext& map, const fms::dispatch::v1::GetMissionResponse& current,
                 std::span<const fms::database::v1::StoredControlCommand> records,
                 snapshots::Milliseconds now, snapshots::Milliseconds state_timeout) {
    const auto& status = current.status();
    const auto& id = status.robot_id();
    const auto* binding = map.binding(id);
    const auto* sample = map.observation(id);
    const auto invalid = std::unexpected(Issue::WrongExecution);
    if (!binding || !sample || !current.has_add_attempt() || current.has_unpublished_revision() ||
        current.instance_id() != sample->state.stamp.session.dispatch_instance ||
        status.state() != api::MISSION_STATE_RUNNING) return invalid;
    auto history = journal::replay(map.environment(), binding->mission, records);
    if (!history) return std::unexpected(history.error());
    if (history->cancellation || current.add_attempt() != history->accepted.attempt() ||
        !MessageDifferencer::Equals(current.mission(), history->latest.effective) ||
        !select_report(*history, map.environment(), status, status.current_node_id()) ||
        !step_for(status, history->latest, *history)) return invalid;
    if (history->binding.step.index > binding->step.index &&
        status.steps(static_cast<int>(binding->step.index)).attempts() != binding->step.attempt) return invalid;
    auto move = snapshots::confirm_move(history->latest.issued, status);
    if (!move || move->confirmed_visit < history->latest.confirmed_before) return invalid;
    if (!map.synchronize_step(history->binding, current.add_attempt(), std::move(*move), now, state_timeout))
        return invalid;
    return {};
}

api::GetExecutionCheckpointRequest checkpoint_request(const std::string& mission_id) {
    api::GetExecutionCheckpointRequest result;
    result.set_mission_id(mission_id);
    result.set_include_route_proof(true);
    return result;
}

std::expected<fms::database::v1::CloseMissionCommandsRequest, Issue>
closure_request(const MapPlanningContext& map, const std::string& robot) {
    const auto* terminal = map.recovered_completion(robot);
    if (!terminal) return std::unexpected(Issue::InconsistentCheckpoint);
    fms::database::v1::CloseMissionCommandsRequest request;
    request.set_robot_id(robot);
    request.set_mission_id(terminal->mission_id);
    request.set_attempt(terminal->add_attempt);
    request.set_dispatch_final_version(terminal->checkpoint_version);
    for (const auto& id : terminal->command_ids) request.add_command_ids(id);
    return request;
}

std::expected<recovery::Evidence, Issue>
recover_parked(const recovery::Ticket& ticket, const RecoveryRecords& records, snapshots::LiveState state) {
    const auto& inventory = records.inventory;
    const auto& id = state.robot.motion.robot_id;
    if (!identifies(ticket, inventory, state) || !records.commands.empty() ||
        std::ranges::contains(inventory.blocked_robots(), id) ||
        std::ranges::any_of(inventory.missions(), [&](const auto& mission) { return mission.robot_id() == id; }))
        return std::unexpected(Issue::IncompleteInventory);
    return recovery::Evidence{std::move(state), recovery::Parked{}};
}

std::expected<recovery::Evidence, Issue>
recover_execution(const recovery::Ticket& ticket, const RecoveryRecords& records, snapshots::LiveState state,
                  const traffic_planning_core::PlanningEnvironment& environment,
                  const mission_planning_core::MissionRequest& job, const Checkpoint& cp,
                  const wire::GetMissionResponse* live) {
    if (!identifies(ticket, records.inventory, state) || ticket->loss.source.environment != environment.id ||
        cp.robot_id() != ticket->loss.robot_id ||
        !owns_mission(records.inventory, cp.robot_id(), cp.mission_id(), cp.add_attempt(), cp.kind() == Checkpoint::ACTIVE))
        return std::unexpected(Issue::IncompleteInventory);
    auto history = journal::replay(environment, job, records.commands);
    if (!history) return std::unexpected(history.error());
    if (!select_report(*history, environment, cp.status(), cp.grant_step()))
        return std::unexpected(Issue::InconsistentCheckpoint);
    auto outcome = resolve(*history, cp, live, ticket->dispatch_instance);
    if (!outcome) return std::unexpected(Issue::InconsistentCheckpoint);
    recovery::Execution proof{std::move(history->binding), std::move(outcome->move), outcome->status,
        history->latest.command_id, cp.add_attempt(), cp.checkpoint_version(), std::move(history->command_ids)};
    return recovery::Evidence{std::move(state), std::move(proof)};
}

} // namespace fleet_control::planning::dispatch
