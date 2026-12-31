#include "state/CommandFeedback.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace traffic_planning_core::state {
namespace {

bool starts_with(const std::vector<std::string>& edges, const std::vector<std::string>& prefix) {
    return prefix.size() <= edges.size() && std::equal(prefix.begin(), prefix.end(), edges.begin());
}

bool movement(Decision decision) {
    return decision == Decision::Start || decision == Decision::Extend || decision == Decision::Reroute;
}

bool matches_prefix(const RobotPlan& plan, const RobotReservations& prior) {
    if (!prior.occupancy || !prior.occupancy->confirmed || prior.unbounded) return false;
    if (plan.decision == Decision::Start) {
        return !plan.execution && !prior.route && prior.occupancy->stationary && !plan.request_id.empty() &&
               plan.previous_end == 0;
    }
    if (!prior.route || prior.route->pending || prior.route->execution != plan.execution) return false;
    const auto& route = *prior.route;
    if (route.base_end != plan.previous_end || route.origin != plan.origin ||
        route.edges.size() != plan.previous_end || !starts_with(plan.edges, route.edges)) return false;
    return std::ranges::includes(plan.stations, route.stations);
}

bool matches_command(const RobotPlan& plan, const CommandReceipt& receipt, const EnvironmentId& environment) {
    if (!receipt.execution || receipt.command_id.empty() || receipt.request_id != plan.request_id) return false;
    const auto& id = *receipt.execution;
    if (id.environment != environment || id.robot_id != plan.robot_id || id.order_id.empty() || id.step_id.empty()) {
        return false;
    }
    if (plan.execution && (!plan.execution->same_step(id) || id.revision < plan.execution->revision)) return false;
    return receipt.issued_edges.size() == plan.base_end && starts_with(plan.edges, receipt.issued_edges);
}

bool valid_spaces(const RobotPlan& plan, const ReservationTable& live) {
    if (plan.base_end <= plan.previous_end || plan.base_end > plan.edges.size()) return false;
    const auto length = plan.base_end - plan.previous_end;
    if (plan.required.size() != 2 * length || plan.speed_limits_mps.size() != length) return false;
    if (plan.return_exit && (plan.return_exit->robot_id != plan.robot_id ||
        plan.return_exit->visit != plan.base_end + 1 || plan.return_exit->area.empty())) return false;
    for (std::size_t i = 0; i < length; ++i) {
        const auto speed = plan.speed_limits_mps[i];
        if (!std::isfinite(speed) || speed <= 0) return false;
        const auto& lane = plan.required[2 * i];
        const auto& node = plan.required[2 * i + 1];
        if (lane.visit != plan.previous_end + i + 1 || node.visit != lane.visit ||
            live.blocker(plan.robot_id, lane) || live.blocker(plan.robot_id, node)) return false;
    }
    return true;
}

CommandHistory& history_for(PlanningState& next, const ExecutionId& id) {
    auto& history = next.commands[id.robot_id];
    if (!history.execution.same_step(id)) {
        history.ids.clear();
        history.latest.reset();
    }
    history.execution = id;
    return history;
}

void recover_ids(PlanningState& next) {
    for (const auto& [robot, records] : next.reservations.robots) {
        if (!records.route) continue;
        const auto& route = *records.route;
        if (!route.rejected_command && !route.pending) continue;
        auto& history = history_for(next, route.execution);
        if (route.rejected_command) history.ids.insert(*route.rejected_command);
        if (route.pending && !route.pending->command_id.empty()) history.ids.insert(route.pending->command_id);
    }
}

void install(PlanningState& next, const RobotPlan& plan, const CommandReceipt& receipt,
             RobotReservations& records, CommandHistory& history) {
    ProtectedRoute route{*receipt.execution, plan.origin, receipt.issued_edges, plan.base_end, {}, plan.stations};
    std::optional<std::string> pending;
    if (receipt.outcome != CommandOutcome::Accepted) {
        route.base_end = plan.previous_end;
        route.pending = PendingExtension{receipt.command_id, plan.base_end};
        pending = receipt.command_id;
        history.latest = CommandAttempt{{*next.last_applied, receipt}, std::move(records.route)};
    }
    if (receipt.outcome == CommandOutcome::Accepted) next.requested_base_ends.erase(plan.robot_id);
    records.route = std::move(route);
    records.planned.clear(); // Расписание построено для исходного пути, включая старое продолжение.
    for (const auto& space : plan.required) records.committed.push_back({space, pending});
    if (plan.return_exit && std::ranges::find(next.returns, *plan.return_exit) == next.returns.end()) {
        next.returns.push_back(*plan.return_exit);
        if (history.latest) history.latest->added_exit = plan.return_exit;
    }
}

bool record(PlanningState& next, const RobotPlan& plan, const CommandReceipt& receipt) {
    if (receipt.outcome == CommandOutcome::NotIssued) return receipt == CommandReceipt{};
    const auto it = next.reservations.robots.find(plan.robot_id);
    if (it == next.reservations.robots.end() || !matches_prefix(plan, it->second) ||
        !matches_command(plan, receipt, next.last_applied->environment) ||
        !valid_spaces(plan, next.reservations)) return false;
    auto& history = history_for(next, *receipt.execution);
    if (!history.ids.insert(receipt.command_id).second) return false;
    history.latest.reset();
    switch (receipt.outcome) {
    case CommandOutcome::Rejected:
        if (it->second.route) it->second.route->rejected_command = receipt.command_id;
        return true;
    case CommandOutcome::Accepted:
    case CommandOutcome::Installed:
    case CommandOutcome::Unknown:
        install(next, plan, receipt, it->second, history);
        return true;
    default: return false;
    }
}

bool pending_rights(const RobotReservations& robot, const CommandAttempt& attempt) {
    const auto& receipt = attempt.feedback.receipt;
    const auto& route = robot.route;
    if (!route || route->execution != receipt.execution || !route->pending ||
        route->pending->command_id != receipt.command_id || route->edges != receipt.issued_edges ||
        route->pending->end_visit != route->edges.size() || route->base_end >= route->edges.size()) return false;
    const auto& before = attempt.previous;
    if (route->base_end != (before ? before->base_end : 0)) return false;
    if (before && (route->origin != before->origin || !route->execution.same_step(before->execution) ||
                   !starts_with(route->edges, before->edges))) return false;
    // Для каждого нового посещения защита включает проезд и узел.
    std::vector<unsigned> counts(route->edges.size() - route->base_end);
    for (const auto& claim : robot.committed) {
        if (claim.pending_command != receipt.command_id) continue;
        if (claim.space.visit <= route->base_end || claim.space.visit > route->edges.size()) return false;
        ++counts[claim.space.visit - route->base_end - 1];
    }
    return std::ranges::all_of(counts, [](unsigned count) { return count == 2; });
}

void accept(RobotReservations& robot) {
    auto& route = *robot.route;
    for (auto& claim : robot.committed) {
        if (claim.pending_command == route.pending->command_id) claim.pending_command.reset();
    }
    route.base_end = route.pending->end_visit;
    route.pending.reset();
}

void invalidate_holds(BaseDependencies& dependencies, const std::string& robot) {
    const auto affected = [&](const auto& entry) {
        const auto& obstacle = entry.second.obstacle;
        return entry.first == robot || (obstacle && obstacle->owner == robot);
    };
    std::erase_if(dependencies.holds, affected);
    std::erase_if(dependencies.trial_holds, affected);
    dependencies.recorded = dependencies.size();
}

void reject(PlanningState& next, RobotReservations& robot, CommandAttempt& attempt) {
    const auto& receipt = attempt.feedback.receipt;
    std::erase_if(robot.committed, [&](const auto& claim) { return claim.pending_command == receipt.command_id; });
    robot.route = std::move(attempt.previous);
    if (robot.route) {
        next.commands.at(receipt.execution->robot_id).execution = robot.route->execution;
        if (receipt.outcome == CommandOutcome::Rejected) robot.route->rejected_command = receipt.command_id;
    }
    if (attempt.added_exit) std::erase(next.returns, *attempt.added_exit);
    for (auto& [key, waiting] : next.queue) {
        std::erase_if(waiting.admitted, [&](const auto& grant) {
            if (grant.second != receipt.command_id || grant.first.passage.robot_id != receipt.execution->robot_id)
                return false;
            if (waiting.ahead == grant.first) waiting.ahead.reset();
            return true;
        });
    }
}

} // namespace

std::expected<PlanningState, PlanningError> resolve_command(const PlanningState& prior,
                                                             const CommandFeedback& feedback) {
    const auto invalid = std::unexpected(PlanningError::FeedbackMismatch);
    const auto& receipt = feedback.receipt;
    if (!receipt.execution || !prior.last_applied || prior.last_applied->environment != feedback.installed_on.environment ||
        prior.last_applied->sequence < feedback.installed_on.sequence) return invalid;
    const auto& id = receipt.execution->robot_id;
    const auto history = prior.commands.find(id);
    if (history == prior.commands.end() || !history->second.latest) return invalid;
    const auto& installed = history->second.latest->feedback;
    if (receipt.outcome != CommandOutcome::Accepted && receipt.outcome != CommandOutcome::Rejected &&
        receipt.outcome != CommandOutcome::Unknown && receipt.outcome != CommandOutcome::CancelledBeforeSend)
        return invalid;
    if (feedback == installed) return prior;
    if (installed.receipt.outcome != CommandOutcome::Installed &&
        installed.receipt.outcome != CommandOutcome::Unknown) return invalid;

    if (receipt.outcome == CommandOutcome::CancelledBeforeSend &&
        installed.receipt.outcome != CommandOutcome::Installed) return invalid;
    auto expected = installed;
    expected.receipt.outcome = receipt.outcome;
    const auto records = prior.reservations.robots.find(id);
    if (expected != feedback || records == prior.reservations.robots.end() ||
        !pending_rights(records->second, *history->second.latest)) return invalid;

    // Исход команды меняет только её права в текущем состоянии. Снимок установки повторно не применяем.
    auto next = prior;
    auto& attempt = *next.commands.at(id).latest;
    attempt.feedback.receipt.outcome = receipt.outcome;
    if (receipt.outcome == CommandOutcome::Unknown) return next;
    auto& robot = next.reservations.robots.at(id);
    if (receipt.outcome == CommandOutcome::Accepted) {
        accept(robot);
        next.requested_base_ends.erase(id);
    } else {
        reject(next, robot, attempt);
    }
    attempt.previous.reset();
    attempt.added_exit.reset();
    if (auto& table = next.base_dependencies) {
        if (table->size() == table->recorded) invalidate_holds(*table, id);
        else table.reset();
    }
    return next;
}

std::expected<void, PlanningError> record_commands(PlanningState& next, const PlanningResult& result,
                                                    const ExecutionFeedback& feedback) {
    const auto invalid = std::unexpected(PlanningError::FeedbackMismatch);
    recover_ids(next);
    if (!feedback.commands) {
        if (!result.plans.empty()) return std::unexpected(PlanningError::RoutingUnavailable);
        return {};
    }
    const auto& batch = *feedback.commands;
    std::set<std::string> processed;
    for (const auto& plan : result.plans) {
        if (!movement(plan.decision)) {
            if (!plan.required.empty() || plan.base_end != plan.previous_end) return invalid;
            continue;
        }
        const auto receipt = batch.find(plan.robot_id);
        if (receipt == batch.end() || !processed.insert(plan.robot_id).second ||
            !record(next, plan, receipt->second)) return invalid;
    }
    if (processed.size() != batch.size()) return invalid;
    return {};
}

} // namespace traffic_planning_core::state
