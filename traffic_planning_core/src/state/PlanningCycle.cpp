#include "state/PlanningCycle.hpp"
#include "motion/MotionAssessment.hpp"
#include "state/CommandFeedback.hpp"
#include "state/PassageQueue.hpp"

#include <algorithm>

namespace traffic_planning_core::state {

std::expected<void, PlanningError> reconcile(const PlanningRequest& request, PlanningResult& result) {
    auto& unresolved = result.unreconciled;
    unresolved = request.state.unreconciled;
    for (const auto& [id, status] : request.snapshot.recovery) {
        if (id.empty()) return std::unexpected(PlanningError::UnknownRobot);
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

Milliseconds review_time(const PlanningResult& result) {
    constexpr Milliseconds interval{200};
    auto next = std::min(result.now, Milliseconds::max() - interval) + interval;
    const auto consider = [&](const auto& report) {
        if (report.review_at) next = std::min(next, *report.review_at);
    };
    for (const auto& motion : result.motion) consider(motion);
    for (const auto& plan : result.plans) consider(plan);
    return std::max(next, result.now);
}

namespace {

bool record_progress(const PlanningState& prior, PlanningState& next, const PlanningResult& result) {
    for (const auto& report : result.motion) {
        if (!report.accepted) continue;
        if (report.execution != report.accepted->execution || report.execution.environment != result.source.environment ||
            report.issue != MotionIssue::None) return false;
        const auto& id = report.execution.robot_id;
        next.observations.insert_or_assign(id, *report.accepted);
        const auto robot = result.reservations.robots.find(id);
        if (robot == result.reservations.robots.end() || !robot->second.route) continue;
        const auto end = robot->second.route->base_end;
        if (motion::extension_requested(prior, *report.accepted, end)) next.requested_base_ends.emplace(id, end);
    }
    return true;
}

} // namespace

std::expected<PlanningState, PlanningError> apply(const PlanningState& prior, const PlanningResult& result,
                                                 const ExecutionFeedback& feedback) {
    const auto mismatch = std::unexpected(PlanningError::FeedbackMismatch);
    if (feedback.status == ApplicationStatus::Discarded) {
        // Отбрасывать можно только расчёт, по которому Control ещё не устанавливал прав.
        if (feedback.commands && std::ranges::any_of(*feedback.commands, [](const auto& entry) {
            return entry.second != CommandReceipt{};
        })) return mismatch;
        return prior;
    }
    if (feedback.status != ApplicationStatus::Applied) return mismatch;
    if (prior.last_applied == result.source) {
        if (prior.last_feedback != feedback) return mismatch;
        return prior;
    }
    if (result.based_on != prior.last_applied) return mismatch;
    if (prior.last_time && result.now < *prior.last_time) return std::unexpected(PlanningError::StaleSnapshot);

    // Даже ошибка в последней квитанции оставляет исходное состояние целиком.
    PlanningState next;
    next.observations = prior.observations;
    next.commands = prior.commands;
    next.queue = prior.queue;
    next.last_applied = result.source;
    next.last_time = result.now;
    next.last_feedback = feedback;
    next.reservations = result.reservations;
    next.flow = result.flow.memory;
    next.returns = result.waiting.returns;
    next.unreconciled = result.unreconciled;
    if (!record_progress(prior, next, result)) return mismatch;
    if (auto recorded = record_commands(next, result, feedback); !recorded) return std::unexpected(recorded.error());
    if (auto updated = update_queue(next.queue, result, feedback); !updated) return std::unexpected(updated.error());
    return next;
}

} // namespace traffic_planning_core::state
