#include "coordination/deadlocks/Returns.hpp"

#include <algorithm>

namespace traffic_planning_core::deadlocks {
namespace {

bool still_required(const RequiredExit& exit, const PlanningState& state, const ReservationTable& live) {
    const auto actual = live.robots.find(exit.robot_id);
    if (actual == live.robots.end()) return false;
    const auto& records = actual->second;
    const auto old = state.reservations.robots.find(exit.robot_id);
    if (old != state.reservations.robots.end() && old->second.route && records.route) {
        const auto& pending = old->second.route->pending;
        if (pending && exit.visit == pending->end_visit + 1 &&
            records.route->rejected_command == pending->command_id) return false;
    }
    if (!records.occupancy || !records.occupancy->confirmed) return true;
    // Удаление изменяемого продолжения не отменяет уже подтверждённый въезд.
    return records.route && records.route->base_end < exit.visit &&
           old != state.reservations.robots.end() && old->second.route &&
           records.route->execution.same_step(old->second.route->execution);
}

} // namespace

std::vector<RequiredExit> known_returns(const PlanningRequest& request,
                                        std::span<const reservations::Estimate> estimates,
                                        const ReservationTable& live) {
    std::vector<RequiredExit> result;
    const auto& graph = request.environment.network();
    for (std::size_t i = 0; i < estimates.size(); ++i) {
        const auto& execution = request.snapshot.executions[i];
        const auto& estimate = estimates[i];
        if (!estimate.report.accepted) continue;
        const auto& route = live.robots.at(execution.id.robot_id).route;
        const auto end = route && route->pending ? route->pending->end_visit : execution.base_end;
        auto exit = reservations::return_after(graph, execution, estimate.path, estimate.report.accepted->visit, end);
        if (exit) result.push_back(std::move(*exit));
    }
    for (const auto& previous : request.state.returns) {
        if (std::ranges::find(result, previous) != result.end()) continue;
        if (still_required(previous, request.state, live)) result.push_back(previous);
    }
    std::ranges::sort(result, {}, &RequiredExit::robot_id);
    return result;
}

} // namespace traffic_planning_core::deadlocks
