#include "StaticRouting.hpp"
#include "RouteSearch.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace traffic_planning_core::routing {
namespace {

bool valid_speed(double speed) {
    return std::isfinite(speed) && speed > 0;
}

} // namespace

std::expected<SearchSpace, PlanningError> robot_space(const TransportNetwork& graph,
    const RobotState& robot, const GeometryProfile* profile, double position_tolerance_m) {
    if (!std::isfinite(position_tolerance_m) || position_tolerance_m < 0) {
        return std::unexpected(PlanningError::InvalidMotionLimits);
    }
    if (!graph.nodes.contains(robot.node_id)) return std::unexpected(PlanningError::UnknownStart);
    const auto load_limit = robot.load_speed_limit_mps.value_or(robot.max_speed_mps);
    if (!valid_speed(robot.max_speed_mps) || !valid_speed(load_limit)) {
        return std::unexpected(PlanningError::InvalidSpeedLimit);
    }
    SearchSpace space{graph, std::min(robot.max_speed_mps, load_limit), {}};
    space.position_tolerance_m = position_tolerance_m;
    if (profile) {
        const auto& state = *robot.geometry;
        auto shape = make_footprint(*profile, state);
        if (!shape) {
            return std::unexpected(shape.error() == GeometryError::UnknownLoad
                ? PlanningError::UnknownLoad : PlanningError::InvalidGeometry);
        }
        space.footprint = std::move(*shape);
        space.device_height_m = state.device_height_m;
        space.initial_heading_rad = *state.heading_rad;
    }
    return space;
}

// После вынужденной остановки внутри Transit разрешено только продолжение
// предыдущего направления. Уже пройденное ребро в оценку не входит.
std::expected<EdgeIds, PlanningError> forced_exit(const TransportNetwork& graph, const RobotState& robot) {
    const auto& start = graph.nodes.at(robot.node_id);
    if (!robot.incoming_edge_id) {
        if (start.point.rules.usage == NodeUsage::Transit) return std::unexpected(PlanningError::InvalidArrival);
        return EdgeIds{};
    }
    if (std::ranges::find(start.incoming, *robot.incoming_edge_id) == start.incoming.end()) {
        return std::unexpected(PlanningError::InvalidArrival);
    }
    EdgeIds prefix;
    const auto* edge = &graph.edges.at(*robot.incoming_edge_id);
    while (edge->next_in_transit) {
        prefix.push_back(*edge->next_in_transit);
        edge = &graph.edges.at(prefix.back());
    }
    return prefix;
}

namespace {

std::expected<RouteEstimate, PlanningError> describe(const SearchSpace& space, const std::string& start,
                                                    EdgeIds edges) {
    auto traversal = space.traverse(start, edges, space.initial_heading_rad);
    if (!traversal) return std::unexpected(traversal.error());
    const auto& metrics = traversal->metrics;
    const auto duration = motion::travel_duration(metrics.seconds);
    if (!duration ||
        metrics.length_m > std::numeric_limits<double>::max() ||
        !std::isfinite(metrics.cost()) || metrics.cost() > std::numeric_limits<double>::max()) {
        return std::unexpected(PlanningError::RouteOutOfRange);
    }
    RouteEstimate result;
    result.geometry = std::move(traversal->geometry);
    if (result.geometry) {
        const auto& goal = edges.empty() ? start : space.graph.edges.at(edges.back()).edge.to;
        auto area = space.stop_area(space.graph.nodes.at(goal).point, traversal->heading_rad);
        if (!area) return std::unexpected(PlanningError::InvalidGeometry);
        result.geometry->at_goal = std::move(*area);
    }
    result.travel_time = duration;
    result.length_m = static_cast<double>(metrics.length_m);
    result.penalty_seconds = static_cast<double>(metrics.penalty);
    result.cost_seconds = static_cast<double>(metrics.cost());
    result.nodes.reserve(edges.size() + 1);
    result.nodes.push_back(start);
    for (const auto& id : edges) result.nodes.push_back(space.graph.edges.at(id).edge.to);
    result.edges = std::move(edges);
    return result;
}

} // namespace

std::optional<PathMetrics> SearchSpace::measure(std::span<const std::string> edges,
                                                std::span<const double> limits) const {
    PathMetrics metrics;
    if (!limits.empty() && limits.size() != edges.size()) return std::nullopt;
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const auto& record = graph.edges.at(edges[i]);
        const auto speed = motion::effective_speed(speed_limit_mps, record, limits.empty() ? speed_limit_mps : limits[i]);
        if (speed <= 0) return std::nullopt;
        metrics.length_m += record.length_m;
        metrics.seconds += static_cast<long double>(record.length_m) / speed;
        metrics.penalty += record.edge.cost;
    }
    return metrics;
}

std::optional<long double> SearchSpace::cost(std::size_t transition) const {
    const auto metrics = measure(graph.transitions[transition].edges);
    if (!metrics) return std::nullopt;
    return objective == Objective::EarliestArrival ? metrics->seconds : metrics->cost();
}

std::expected<void, PlanningError> set_goals(SearchSpace& space, const std::string& goal,
                                             const std::optional<std::string>& arrival_node) {
    const auto& graph = space.graph;
    if (!graph.nodes.contains(goal) && !graph.stations.contains(goal)) {
        return std::unexpected(PlanningError::UnknownGoal);
    }
    const auto destinations = graph.destinations(goal);
    if (destinations.empty()) return std::unexpected(PlanningError::DestinationForbidden);
    if (arrival_node) {
        if (std::ranges::find(destinations, *arrival_node) == destinations.end())
            return std::unexpected(PlanningError::DestinationForbidden);
        space.goals = {*arrival_node};
    } else {
        space.goals.insert(destinations.begin(), destinations.end());
    }
    return {};
}

std::expected<RouteEstimate, PlanningError> evaluate(const TransportNetwork& graph, const RobotState& robot,
                                                     const std::string& goal,
                                                     std::optional<std::size_t> max_expansions,
                                                     const GeometryProfile* profile,
                                                     double position_tolerance_m,
                                                     const std::optional<std::string>& arrival_node) {
    auto space = robot_space(graph, robot, profile, position_tolerance_m);
    if (!space) return std::unexpected(space.error());
    if (auto result = set_goals(*space, goal, arrival_node); !result) return std::unexpected(result.error());
    auto prefix = forced_exit(graph, robot);
    if (!prefix) return std::unexpected(prefix.error());
    const auto& start = prefix->empty() ? robot.node_id : graph.edges.at(prefix->back()).edge.to;
    const auto& node = graph.nodes.at(start);
    auto heading = space->initial_heading_rad;
    if (!prefix->empty()) {
        const auto exit = space->traverse(robot.node_id, *prefix, heading);
        if (!exit) return std::unexpected(exit.error());
        heading = exit->heading_rad;
    }
    const auto finish = space->can_finish(node, heading);
    if (!finish) return std::unexpected(finish.error());
    if (*finish) return describe(*space, robot.node_id, std::move(*prefix));
    if (!prefix->empty() && !node.point.rules.through) return std::unexpected(PlanningError::NoRoute);
    SearchBudget budget(max_expansions);
    const auto lower_bounds = reverse_dijkstra(*space, budget);
    if (!lower_bounds) return std::unexpected(lower_bounds.error());
    const auto* incoming = robot.incoming_edge_id ? &*robot.incoming_edge_id : nullptr;
    if (!prefix->empty()) incoming = &prefix->back();
    const auto tail = a_star(*space, start, *lower_bounds, budget, heading, incoming);
    if (!tail) return std::unexpected(tail.error());
    prefix->insert(prefix->end(), tail->begin(), tail->end());
    return describe(*space, robot.node_id, std::move(*prefix));
}

} // namespace traffic_planning_core::routing
