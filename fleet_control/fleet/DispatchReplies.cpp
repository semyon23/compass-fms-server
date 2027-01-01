#include "fleet/DispatchCommands.hpp"

#include "fleet/PlanningObservations.hpp"
#include "fleet/DispatchRoute.hpp"

#include <google/protobuf/util/message_differencer.h>

namespace fleet_control::planning::dispatch {
namespace {

namespace wire = fms::dispatch::v1;
namespace api = fms::v1;
using google::protobuf::util::MessageDifferencer;
using snapshots::Milliseconds;

const api::StepStatus* step_for(const Command& command, const api::MissionStatus& status) {
    const auto& id = command.next.id;
    if (status.mission_id() != command.binding.mission.mission_id || status.robot_id() != id.robot_id)
        return nullptr;
    const auto attempt = command.binding.step.attempt;
    const api::StepStatus* found = nullptr;
    for (const auto& step : status.steps()) {
        if (step.node_id() != id.step_id) continue;
        if (found || step.attempts() != attempt) return nullptr;
        found = &step;
    }
    return found;
}

bool same_update(const Command& command, const api::MoveProgress& progress) {
    return progress.revision() == command.next.id.revision &&
           progress.released_nodes() == command.released_nodes() &&
           progress.total_nodes() == command.next.edges.size() + 1;
}

bool same_route(const api::Mission& mission, const Command& command, const api::MoveStep& expected) {
    if (mission.mission_id() != command.binding.mission.mission_id ||
        mission.robot_id() != command.next.id.robot_id) return false;
    bool found = false;
    for (const auto& step : mission.nodes()) {
        if (step.id() != command.next.id.step_id) continue;
        if (found || !step.has_move() || !MessageDifferencer::Equals(step.move(), expected)) return false;
        found = true;
    }
    return found;
}

bool rejected_start(const Command& command, const api::MissionStatus& status, const api::StepStatus& step) {
    // ActiveMission::fail очищает current_node_id. Идентификатор шага остаётся в StepStatus.
    return !command.previous && status.state() == api::MISSION_STATE_FAILED &&
           status.current_node_id().empty() && step.state() == api::STEP_STATE_FAILED &&
           status.error().code() == api::MISSION_ERROR_CODE_ORDER_REJECTED &&
           (status.error().node_id().empty() || status.error().node_id() == step.node_id());
}

} // namespace

bool PreparedRequest::matches(const MapPlanningContext& map, const Ticket& ticket) const {
    return ticket && ticket == sent_ && environment_.get() == &map.environment();
}

std::optional<PreparedRequest::StartTimes> PreparedRequest::start_times(const api::MissionStatus& status) const {
    const auto* step = step_for(*draft_, status);
    if (!step || !status.has_started_at() || !step->has_started_at()) return {};
    return StartTimes{status.started_at(), step->started_at()};
}

MapResult<Handling> PreparedRequest::acknowledge(MapPlanningContext& map, const Ticket& ticket,
    const wire::AddMissionResponse& reply, Milliseconds now) {
    if (!matches(map, ticket) || draft_->previous)
        return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    const auto& status = reply.status();
    const auto* step = step_for(*draft_, status);
    if (!step || status.state() != api::MISSION_STATE_RUNNING || status.current_node_id() != step->node_id() ||
        step->state() != api::STEP_STATE_RUNNING)
        return map.report_command(ticket, Delivery::Unknown, now);

    return confirm_delivery(map, ticket, start_times(status), now);
}

MapResult<Handling> PreparedRequest::acknowledge(MapPlanningContext& map, const Ticket& ticket,
    const wire::ExtendMissionResponse& reply, Milliseconds now) {
    if (!matches(map, ticket) || !draft_->previous)
        return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    if (!reply.has_progress() || !same_update(*draft_, reply.progress()))
        return map.report_command(ticket, Delivery::Unknown, now);
    return confirm_delivery(map, ticket, started_, now);
}

MapResult<Handling> PreparedRequest::confirm_delivery(MapPlanningContext& map, const Ticket& ticket,
    std::optional<StartTimes> started, Milliseconds now) {
    auto result = map.report_command(ticket, Delivery::Acknowledged, now);
    if (!result || *result != Handling::AwaitingRobot) return result;
    started_ = std::move(started);
    acknowledged_ = true;
    if (!early_status_) return result;
    auto status = std::move(*early_status_);
    early_status_.reset();
    return observe(map, ticket, draft_->dispatch_instance, status, now);
}

MapResult<Handling> PreparedRequest::observe(MapPlanningContext& map, const Ticket& ticket,
    std::string_view instance, const api::MissionStatus& status, Milliseconds now) {
    if (!matches(map, ticket) || instance != draft_->dispatch_instance)
        return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    // В потоке нет номера AddMission. После потери RPC нужна адресная сверка с Dispatch.
    const auto observed = start_times(status);
    if (!observed) return std::unexpected(PlanningFailure{MapFailure::WrongExecution});
    if (!acknowledged_) {
        // Пока Extend в пути, поток ещё может нести прогресс предыдущей выдачи.
        const auto* step = step_for(*draft_, status);
        if (draft_->previous && step && step->has_move() && status.state() == api::MISSION_STATE_RUNNING &&
            step->state() == api::STEP_STATE_RUNNING && status.current_node_id() == step->node_id() &&
            step->move().revision() == draft_->previous->issued.id.revision)
            return Handling::AwaitingDispatch;
        // Поток может опередить RPC. Сохраняем один статус без изменения прав на карте.
        early_status_ = status;
        return Handling::AwaitingDispatch;
    }
    if (!started_ || !MessageDifferencer::Equals(started_->mission, observed->mission) ||
        !MessageDifferencer::Equals(started_->step, observed->step))
        return std::unexpected(PlanningFailure{MapFailure::WrongExecution});
    return report(map, ticket, status, now, RobotReply::Source::MissionStream);
}

wire::GetMissionRequest PreparedRequest::observation_request() const {
    wire::GetMissionRequest request;
    request.set_mission_id(draft_->binding.mission.mission_id);
    request.set_expected_robot_id(draft_->next.id.robot_id);
    request.set_expected_instance_id(draft_->dispatch_instance);
    request.set_expected_add_attempt(add_attempt_);
    return request;
}

MapResult<Handling> PreparedRequest::reconcile(MapPlanningContext& map, const Ticket& ticket,
    const wire::GetMissionResponse& current, Milliseconds now) {
    if (!matches(map, ticket)) return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    if (current.instance_id() != draft_->dispatch_instance || !current.has_add_attempt() ||
        current.add_attempt() != add_attempt_ || current.has_unpublished_revision() ||
        !same_route(current.mission(), *draft_, effective_))
        return std::unexpected(PlanningFailure{MapFailure::WrongExecution});
    const auto observed = start_times(current.status());
    if (started_ && (!observed || !MessageDifferencer::Equals(started_->mission, observed->mission) ||
                     !MessageDifferencer::Equals(started_->step, observed->step)))
        return std::unexpected(PlanningFailure{MapFailure::WrongExecution});
    auto result = report(map, ticket, current.status(), now, RobotReply::Source::ScopedRead);
    if (result) {
        started_ = observed;
        acknowledged_ = true;
        early_status_.reset();
    }
    return result;
}

MapResult<Handling> PreparedRequest::report(MapPlanningContext& map, const Ticket& ticket,
    const api::MissionStatus& status, Milliseconds now, RobotReply::Source source) const {
    const auto invalid = std::unexpected(PlanningFailure{MapFailure::WrongExecution, draft_->next.id.robot_id});
    const auto* step = step_for(*draft_, status);
    if (!step) return invalid;
    if (rejected_start(*draft_, status, *step)) {
        const RobotReply reply{RobotReply::Result::Rejected, 0, draft_->next.origin, false, add_attempt_};
        return map.report_command(ticket, reply, now);
    }
    const bool running = status.state() == api::MISSION_STATE_RUNNING &&
                         status.current_node_id() == step->node_id() && step->state() == api::STEP_STATE_RUNNING;
    if (running && !draft_->previous && !step->has_move()) return Handling::AwaitingRobot;
    if (!step->has_move()) return invalid;
    const auto& progress = step->move();
    if (!same_update(*draft_, progress)) return invalid;
    if (status.state() == api::MISSION_STATE_COMPLETED) {
        if (draft_->binding.step.index + 1 != draft_->binding.mission.requirements.steps.size()) return invalid;
        if (!status.current_node_id().empty() || !route::completed(effective_, *step)) return invalid;
        const RobotReply reply{RobotReply::Result::Completed, progress.last_node_index(), progress.last_node_id(),
                               false, add_attempt_};
        return map.report_command(ticket, reply, now);
    }
    if (!running) return invalid;
    if (!progress.update_rejected().empty()) {
        if (!draft_->previous || progress.confirmed_revision() != draft_->previous->issued.id.revision)
            return invalid;
        const RobotReply reply{RobotReply::Result::Rejected, progress.last_node_index(), progress.last_node_id(),
                               progress.waiting_for_release(), add_attempt_};
        return map.report_command(ticket, reply, now);
    }
    if (progress.confirmed_revision() != progress.revision()) {
        if (!draft_->previous || progress.confirmed_revision() != draft_->previous->issued.id.revision)
            return invalid;
        return Handling::AwaitingRobot;
    }
    const auto confirmed = snapshots::confirm_move(
        {draft_->next, draft_->binding.mission.mission_id, draft_->order_update, step->attempts()}, status);
    if (!confirmed) return invalid;
    const RobotReply reply{RobotReply::Result::Accepted, confirmed->confirmed_visit, confirmed->confirmed_node,
                           confirmed->waiting_for_release, add_attempt_, source};
    return map.report_command(ticket, reply, now);
}

} // namespace fleet_control::planning::dispatch
