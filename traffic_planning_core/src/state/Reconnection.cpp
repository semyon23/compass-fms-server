#include "state/Reconnection.hpp"
#include "traffic_planning_core/TrafficPlanner.hpp"

namespace traffic_planning_core {

std::expected<PlanningState, PlanningError>
TrafficPlanner::interrupt(const PlanningState& prior, const Interruption& event) const {
    return interrupt(prior, std::span{&event, 1});
}

std::expected<PlanningState, PlanningError>
TrafficPlanner::interrupt(const PlanningState& prior, std::span<const Interruption> events) const {
    // Один снимок на перезапуск всей карты. Невалидное событие отменяет всю группу.
    if (events.empty()) return std::unexpected(PlanningError::UnknownRobot);
    auto next = prior;
    next.last_feedback.reset();
    next.base_dependencies.reset();
    for (const auto& event : events) {
        if (event.robot_id.empty()) return std::unexpected(PlanningError::UnknownRobot);
        if (event.source.environment.map_id.empty()) return std::unexpected(PlanningError::MissingMapId);
        if (next.last_applied && next.last_applied->environment != event.source.environment)
            return std::unexpected(PlanningError::EnvironmentMismatch);
        if (!event.source.sequence || (next.last_applied && event.source.sequence <= next.last_applied->sequence) ||
            event.at < next.last_time.value_or(Milliseconds::zero()))
            return std::unexpected(PlanningError::StaleSnapshot);
        if (event.reason != Reconciliation::Disconnected && event.reason != Reconciliation::MissingHistory)
            return std::unexpected(PlanningError::UnreconciledExecution);

        next.last_applied = event.source;
        next.last_time = event.at;
        next.connection_losses[event.robot_id] = {event.source.sequence, event.at};
        auto& records = next.reservations.robots[event.robot_id];
        if (records.occupancy) records.occupancy->confirmed = false;
        records.planned.clear();
        if (event.reason == Reconciliation::MissingHistory || !records.occupancy) {
            next.unreconciled.insert(event.robot_id);
            records.unbounded = true;
        }
    }
    return next;
}

} // namespace traffic_planning_core

namespace traffic_planning_core::state {
namespace {

MotionIssue check_reply(const PlanningRequest& request, const std::string& id, std::uint64_t sequence,
                        Milliseconds observed_at) {
    const auto& snapshot = request.snapshot;
    const auto event = snapshot.recovery.find(id);
    if (event != snapshot.recovery.end() && event->second == Reconciliation::Disconnected) {
        return MotionIssue::Disconnected;
    }
    const auto lost = request.state.connection_losses.find(id);
    if (lost == request.state.connection_losses.end()) return MotionIssue::None;

    const bool journal_known = event == snapshot.recovery.end()
        ? !request.state.unreconciled.contains(id)
        : event->second == Reconciliation::Verified;
    if (!journal_known) return MotionIssue::AwaitingReconnection;
    // Control связывает ответ с запросом Dispatch. Повтор старого State не становится новым ответом.
    const auto reply = snapshot.reconnections.find(id);
    if (reply == snapshot.reconnections.end() || reply->second.disconnect_snapshot != lost->second.snapshot ||
        reply->second.observation_sequence != sequence || observed_at < lost->second.at) {
        return MotionIssue::AwaitingReconnection;
    }
    return MotionIssue::None;
}

void update_connections(const PlanningRequest& request, PlanningResult& result) {
    const auto& snapshot = request.snapshot;
    auto& losses = result.connection_losses;
    losses = request.state.connection_losses;
    const ConnectionLoss loss{snapshot.id.sequence, snapshot.now};
    for (const auto& path : snapshot.executions) {
        if (path.observation && !path.observation->connected) losses[path.id.robot_id] = loss;
    }
    for (const auto& [id, event] : snapshot.recovery) {
        if (event == Reconciliation::Disconnected) losses[id] = loss;
    }
    // До проверки геометрии, исполнения и всех выданных прав ответ ещё не принят.
    std::erase_if(losses, [&](const auto& entry) {
        const auto it = result.reservations.robots.find(entry.first);
        return it != result.reservations.robots.end() && it->second.occupancy && it->second.occupancy->confirmed;
    });
}

} // namespace

MotionIssue check_reconnection(const PlanningRequest& request, const MotionObservation& sample) {
    const auto& id = sample.execution.robot_id;
    const auto issue = check_reply(request, id, sample.sequence, sample.observed_at);
    if (issue != MotionIssue::None || !request.state.connection_losses.contains(id)) return issue;
    if (sample.status == MotionStatus::Interrupted) return MotionIssue::AwaitingReconnection;
    // У стоянки и нового исполнения могут быть разные счётчики наблюдений.
    const auto previous = request.state.observations.find(id);
    if (previous != request.state.observations.end() && previous->second.execution.same_step(sample.execution) &&
        sample.sequence <= previous->second.sequence) {
        return MotionIssue::AwaitingReconnection;
    }
    return MotionIssue::None;
}

bool confirmed_parking(const PlanningRequest& request, const std::string& id, const StationaryObservation& sample) {
    if (check_reply(request, id, sample.sequence, sample.observed_at) != MotionIssue::None) return false;
    if (!request.state.connection_losses.contains(id)) return true;

    const auto& robots = request.state.reservations.robots;
    const auto prior = robots.find(id);
    if (prior == robots.end() || !prior->second.occupancy) return true;
    const auto& parked = prior->second.occupancy->stationary;
    return !parked || sample.sequence > parked->sequence;
}

std::expected<void, PlanningError> reconcile(const PlanningRequest& request, PlanningResult& result) {
    update_connections(request, result);
    auto& unresolved = result.unreconciled;
    unresolved = request.state.unreconciled;
    for (const auto& [id, status] : request.snapshot.recovery) {
        if (id.empty()) return std::unexpected(PlanningError::UnknownRobot);
        if (status == Reconciliation::Disconnected) {
            // Отсутствие связи само по себе не означает потери журнала команд.
            result.reservations.robots.try_emplace(id);
            continue;
        }
        if (status == Reconciliation::MissingHistory) {
            unresolved.insert(id);
            continue;
        }
        const auto robot = result.reservations.robots.find(id);
        if (status != Reconciliation::Verified || robot == result.reservations.robots.end() ||
            robot->second.unbounded || !robot->second.occupancy || !robot->second.occupancy->confirmed) {
            return std::unexpected(PlanningError::UnreconciledExecution);
        }
        unresolved.erase(id);
    }
    // Потерянная запись журнала может скрывать команду за пределами последней позы.
    for (const auto& id : unresolved) result.reservations.robots[id].unbounded = true;
    return {};
}

} // namespace traffic_planning_core::state
