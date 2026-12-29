#include "coordination/deadlocks/Returns.hpp"

#include <algorithm>

namespace traffic_planning_core::deadlocks {
namespace {

bool still_required(const RequiredExit& exit, const PlanningState& state, const ReservationTable& live) {
    const auto actual = live.robots.find(exit.robot_id);
    if (actual == live.robots.end()) return false;
    const auto& records = actual->second;
    if (!records.occupancy || !records.occupancy->confirmed) return true;
    // Удаление изменяемого продолжения не отменяет уже подтверждённый въезд.
    const auto old = state.reservations.robots.find(exit.robot_id);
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
        const auto end = execution.base_end;
        const auto& estimate = estimates[i];
        if (!estimate.report.accepted || !end || end >= execution.edges.size()) continue;
        const auto& incoming = graph.edges.at(execution.edges[end - 1]);
        const auto& outgoing = graph.edges.at(execution.edges[end]);
        if (incoming.lane != outgoing.lane || graph.nodes.at(incoming.edge.to).neighbours.size() != 1) continue;

        // Только известный возврат после уже выданного въезда. Будущую миссию не предполагаем.
        OccupiedArea passage;
        for (auto edge = end; edge < execution.edges.size(); ++edge) {
            const auto& leg = estimate.path.legs.at(edge - estimate.report.accepted->visit);
            if (!leg.swept || !leg.at_end) break;
            passage.append(*leg.swept);
            passage.append(*leg.at_end);
            const auto& target = graph.nodes.at(graph.edges.at(execution.edges[edge]).edge.to);
            if (target.allows_stop()) break;
        }
        if (!passage.empty()) result.push_back({execution.id.robot_id, end + 1, std::move(passage)});
    }
    for (const auto& previous : request.state.returns) {
        if (std::ranges::find(result, previous.robot_id, &RequiredExit::robot_id) != result.end()) continue;
        if (still_required(previous, request.state, live)) result.push_back(previous);
    }
    std::ranges::sort(result, {}, &RequiredExit::robot_id);
    return result;
}

} // namespace traffic_planning_core::deadlocks
