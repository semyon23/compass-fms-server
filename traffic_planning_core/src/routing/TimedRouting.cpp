#include "routing/Sipp.hpp"
#include "geometry/Polygon.hpp"

#include <algorithm>

namespace traffic_planning_core::routing {
namespace {

std::expected<TimedStart, PlanningError> departure(const ExecutionState& execution,
    const reservations::Estimate& estimate, const RobotReservations& records,
    const RobotState& robot, const TransportNetwork& graph) {
    const auto& report = estimate.report;
    if (!report.accepted || !execution.surroundings || !records.route || records.route->pending ||
        execution.command_pending) return std::unexpected(PlanningError::InsufficientData);
    if (report.base_needs_review) return std::unexpected(PlanningError::StartBlocked);
    const auto& sample = *report.accepted;
    const auto end = execution.base_end;
    const auto& base = report.visits.at(end - report.visits.front().visit);
    if (!base.departure_at) return std::unexpected(PlanningError::InsufficientData);
    // Заменять ещё не выполненную операцию другим путём нельзя.
    for (const auto& operation : execution.operations) {
        if (operation.visit > end) return std::unexpected(PlanningError::UnreconciledExecution);
    }
    const auto& node = graph.nodes.at(base.node_id).point;
    const auto incoming = end == 0 ? robot.incoming_edge_id : std::optional{execution.edges[end - 1]};
    const auto* last = sample.visit == end ? nullptr : &estimate.path.legs.at(end - sample.visit - 1);
    const auto& area = last ? last->at_end : estimate.path.current;
    if (!area) return std::unexpected(PlanningError::InsufficientData);
    const Pose pose = last ? Pose{node.position, last->heading_rad}
                           : Pose{sample.position.value_or(node.position), *robot.geometry->heading_rad};
    TimedStart start{base.node_id, pose, incoming, end, *base.departure_at, *execution.surroundings,
                     *area, execution.position_tolerance_m};
    if (auto blocked = start.context.first_blocked_edge; blocked && *blocked >= end) {
        start.closed_edge = execution.edges.at(*blocked);
    }
    return start;
}

std::expected<TimedStart, PlanningError> origin(const PlanningRequest& request, const MovementRequest& candidate,
    const RobotState& robot, const RobotReservations& records, std::span<const reservations::Estimate> estimates) {
    if (!records.occupancy || !records.occupancy->confirmed || records.unbounded ||
        !robot.geometry || !robot.geometry->heading_rad) {
        return std::unexpected(PlanningError::InsufficientData);
    }
    const auto& snapshot = request.snapshot;
    for (std::size_t i = 0; i < snapshot.executions.size(); ++i) {
        const auto& execution = snapshot.executions[i];
        if (execution.id.robot_id == robot.robot_id) {
            if (candidate.timing->idle_surroundings || candidate.timing->idle_position_tolerance_m != 0.) {
                return std::unexpected(PlanningError::InvalidExecution);
            }
            return departure(execution, estimates[i], records, robot, request.environment.network());
        }
    }
    const auto& context = candidate.timing->idle_surroundings;
    if (!robot.stationary || !context || records.route) return std::unexpected(PlanningError::InsufficientData);
    if (context->first_blocked_edge || !std::ranges::all_of(context->no_stop_areas, geometry::simple_polygon) ||
        std::ranges::any_of(context->occupied, &OccupiedArea::empty) ||
        std::ranges::any_of(context->required_exits, &OccupiedArea::empty)) {
        return std::unexpected(PlanningError::InvalidExecution);
    }
    const auto& node = request.environment.network().nodes.at(robot.node_id).point;
    // Стоянка вне узла не задаёт траекторию возврата на граф.
    if (robot.stationary->position != node.position) return std::unexpected(PlanningError::InvalidArrival);
    return TimedStart{robot.node_id, {robot.stationary->position, *robot.geometry->heading_rad},
                      robot.incoming_edge_id, 0, snapshot.now, *context, records.occupancy->space.area,
                      candidate.timing->idle_position_tolerance_m};
}

} // namespace

std::expected<RouteEstimate, PlanningError> evaluate_timed(const PlanningRequest& request,
    const MovementRequest& candidate, const RobotState& robot, const GeometryProfile* profile,
    const ReservationTable& table, std::span<const reservations::Estimate> estimates, TimedOptions options) {
    const auto deadline = candidate.timing->latest_arrival;
    if (deadline < request.snapshot.now || deadline == Milliseconds::max()) {
        return std::unexpected(PlanningError::InvalidTimeWindow);
    }
    for (const auto& [id, records] : table.robots) {
        if (records.unbounded) return std::unexpected(PlanningError::InsufficientData);
    }
    const auto& graph = request.environment.network();
    const auto start = origin(request, candidate, robot, table.robots.at(robot.robot_id), estimates);
    if (!start) return std::unexpected(start.error());
    auto space = robot_space(graph, robot, profile, start->position_tolerance_m);
    if (!space) return std::unexpected(space.error());
    if (!space->footprint) return std::unexpected(PlanningError::InsufficientData);
    space->objective = options.objective;
    if (auto result = set_goals(*space, candidate.goal_id); !result) return std::unexpected(result.error());
    if (start->time > deadline) return std::unexpected(PlanningError::NoRouteWithinWindow);
    if (robot.stationary) {
        if (auto check = forced_exit(graph, robot); !check) return std::unexpected(check.error());
    }
    const reservations::Resources resources(graph, request.snapshot);
    const reservations::Calendar calendar(table, robot.robot_id, request.snapshot.now, options.limits, options.exits);
    SearchBudget budget(request.max_route_expansions);
    return sipp({*space, resources, calendar, *start, candidate.goal_id, deadline,
                 {robot.robot_id, request.snapshot.required_exits, request.snapshot.minimum_robot_gap_m}, options}, budget);
}

} // namespace traffic_planning_core::routing
