#include "routing/Sipp.hpp"
#include "routing/ApproachSearch.hpp"
#include "geometry/Polygon.hpp"

#include <algorithm>
#include <cmath>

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
                     *area, execution.stop_margin_m()};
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
            if (candidate.timing->idle_surroundings || candidate.timing->idle_position_tolerance_m != 0. ||
                candidate.timing->start_position_tolerance_m) {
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
    const auto radius = candidate.timing->start_position_tolerance_m.value_or(candidate.timing->idle_position_tolerance_m);
    if (!std::isfinite(radius) || radius < 0.) return std::unexpected(PlanningError::InvalidMotionLimits);
    if (!node.start_tolerance(radius).contains(node.position, robot.stationary->position))
        return std::unexpected(PlanningError::InvalidArrival);
    return TimedStart{robot.node_id, {robot.stationary->position, *robot.geometry->heading_rad},
                      robot.incoming_edge_id, 0, snapshot.now, *context, records.occupancy->space.area,
                      candidate.timing->idle_position_tolerance_m};
}

} // namespace

std::expected<RouteEstimate, PlanningError> evaluate_timed(const PlanningRequest& request,
    const MovementRequest& candidate, const RobotState& robot, const GeometryProfile* profile,
    const ReservationTable& table, std::span<const reservations::Estimate> estimates, TimedOptions options) {
    const auto deadline = candidate.timing->latest_arrival;
    if (!candidate.timing->valid_at(request.snapshot.now)) {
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
    if (auto result = set_goals(*space, candidate.goal_id, candidate.arrival_node_id); !result)
        return std::unexpected(result.error());
    if (start->time > deadline) return std::unexpected(PlanningError::NoRouteWithinWindow);
    if (robot.stationary) {
        if (auto check = forced_exit(graph, robot); !check) return std::unexpected(check.error());
    }
    const reservations::Resources resources(graph, request.snapshot);
    const reservations::Calendar calendar(table, robot.robot_id, request.snapshot.now, options.limits, options.exits);
    SearchBudget budget(request.max_route_expansions, options.expired);
    return sipp({*space, resources, calendar, *start, candidate.goal_id, deadline,
                 {robot.robot_id, request.snapshot.required_exits, request.snapshot.minimum_robot_gap_m},
                 options, candidate.timing->waiting_allowance}, budget);
}

std::expected<const Distances*, PlanningError>
ApproachSearch::bounds(const ProbeInput& input, const RouteProbe& probe, RouteBatch& batch) {
    const auto& graph = input.request.environment.network();
    const auto& robot = input.robot;
    if (!robot.stationary) return std::unexpected(PlanningError::InsufficientData);
    if (!graph.nodes.contains(robot.node_id)) return std::unexpected(PlanningError::UnknownStart);
    const auto speed = robot.load_speed_limit_mps.value_or(robot.max_speed_mps);
    if (!std::isfinite(speed) || speed <= 0 || !std::isfinite(robot.max_speed_mps) || robot.max_speed_mps <= 0)
        return std::unexpected(PlanningError::InvalidSpeedLimit);
    const Key key{probe.arrival_node_id, std::min(robot.max_speed_mps, speed)};
    SearchSpace space{graph, key.second, {}};
    space.objective = Objective::EarliestArrival;
    if (auto valid = set_goals(space, probe.target_id, probe.arrival_node_id); !valid)
        return std::unexpected(valid.error());
    const auto cached = bounds_.find(key);
    if (cached != bounds_.end()) return &cached->second;

    SearchBudget budget({}, input.expired);
    ++batch.reverse_searches;
    auto distances = reverse_dijkstra(space, budget);
    if (!distances) return std::unexpected(distances.error());
    return &bounds_.emplace(key, std::move(*distances)).first->second;
}

std::expected<Approach, PlanningError>
ApproachSearch::evaluate(const ProbeInput& input, ProbeMode mode, const RouteProbe& probe, RouteBatch& batch) {
    const auto distances = bounds(input, probe, batch);
    if (!distances) return std::unexpected(distances.error());
    const auto& request = input.request;
    const auto& start = input.robot.node_id;
    const auto found = (*distances)->find(start);
    // Внутренние точки транзитного перехода отсутствуют в обратном индексе.
    if (found == (*distances)->end() &&
        request.environment.network().nodes.at(start).point.rules.usage != NodeUsage::Transit)
        return std::unexpected(PlanningError::NoRoute);
    if (mode == ProbeMode::LowerBound) {
        const auto ms = found == (*distances)->end() ? 0.L : std::floor(found->second * 1000.L);
        if (!std::isfinite(ms) || ms >= static_cast<long double>(Milliseconds::max().count()))
            return std::unexpected(PlanningError::RouteOutOfRange);
        const Milliseconds lower{static_cast<Milliseconds::rep>(ms)};
        if (lower > window_.latest_arrival - request.snapshot.now)
            return std::unexpected(PlanningError::NoRouteWithinWindow);
        return Approach{lower};
    }

    if (input.expired && input.expired()) return std::unexpected(PlanningError::SearchLimitReached);
    const MovementRequest move{probe.request_id, probe.robot_id, probe.target_id, window_,
                               MissionPriority::Normal, probe.arrival_node_id};
    TimedOptions options{Objective::EarliestArrival};
    options.bounds = *distances;
    options.expired = input.expired;
    ++batch.timed_searches;
    const auto route = evaluate_timed(request, move, input.robot, input.profile, input.table, input.estimates, options);
    if (!route) return std::unexpected(route.error());
    if (!route->schedule || route->schedule->visits.empty() || route->nodes.empty() ||
        route->nodes.back() != probe.arrival_node_id) return std::unexpected(PlanningError::InsufficientData);
    return Approach{route->schedule->visits.back().arrival - request.snapshot.now, route->length_m};
}

} // namespace traffic_planning_core::routing
