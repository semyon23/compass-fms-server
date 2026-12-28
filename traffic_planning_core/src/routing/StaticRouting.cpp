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

std::expected<SearchSpace, PlanningError> search_space(const TransportNetwork& graph,
                                                      const RobotState& robot, const std::string& goal) {
    if (!graph.nodes.contains(robot.node_id)) return std::unexpected(PlanningError::UnknownStart);
    if (!graph.nodes.contains(goal) && !graph.stations.contains(goal)) {
        return std::unexpected(PlanningError::UnknownGoal);
    }
    const auto destinations = graph.destinations(goal);
    if (destinations.empty()) return std::unexpected(PlanningError::DestinationForbidden);
    const auto load_limit = robot.load_speed_limit_mps.value_or(robot.max_speed_mps);
    if (!valid_speed(robot.max_speed_mps) || !valid_speed(load_limit)) {
        return std::unexpected(PlanningError::InvalidSpeedLimit);
    }
    return SearchSpace{graph, std::min(robot.max_speed_mps, load_limit),
                       {destinations.begin(), destinations.end()}};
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

std::expected<RouteEstimate, PlanningError> describe(const SearchSpace& space, const std::string& start,
                                                    EdgeIds edges) {
    const auto metrics = space.measure(edges);
    if (!metrics) return std::unexpected(PlanningError::NoRoute);
    using Milliseconds = std::chrono::milliseconds;
    const auto ms = std::round(metrics->seconds * 1000);
    if (!std::isfinite(ms) || ms >= static_cast<long double>(Milliseconds::max().count()) ||
        metrics->length_m > std::numeric_limits<double>::max() ||
        !std::isfinite(metrics->cost()) || metrics->cost() > std::numeric_limits<double>::max()) {
        return std::unexpected(PlanningError::RouteOutOfRange);
    }
    RouteEstimate result;
    result.travel_time = Milliseconds{static_cast<Milliseconds::rep>(edges.empty() ? 0 : std::max(1.L, ms))};
    result.length_m = static_cast<double>(metrics->length_m);
    result.penalty_seconds = static_cast<double>(metrics->penalty);
    result.cost_seconds = static_cast<double>(metrics->cost());
    result.nodes.reserve(edges.size() + 1);
    result.nodes.push_back(start);
    for (const auto& id : edges) result.nodes.push_back(space.graph.edges.at(id).edge.to);
    result.edges = std::move(edges);
    return result;
}

} // namespace

std::optional<PathMetrics> SearchSpace::measure(std::span<const std::string> edges) const {
    PathMetrics metrics;
    for (const auto& id : edges) {
        const auto& record = graph.edges.at(id);
        const auto speed = std::min({speed_limit_mps, record.edge.max_speed.value_or(speed_limit_mps),
                                     record.zone_speed_limit.value_or(speed_limit_mps)});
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
    return metrics->cost();
}

std::expected<RouteEstimate, PlanningError> evaluate(const TransportNetwork& graph, const RobotState& robot,
                                                     const std::string& goal,
                                                     std::optional<std::size_t> max_expansions) {
    const auto space = search_space(graph, robot, goal);
    if (!space) return std::unexpected(space.error());
    auto prefix = forced_exit(graph, robot);
    if (!prefix) return std::unexpected(prefix.error());
    const auto& start = prefix->empty() ? robot.node_id : graph.edges.at(prefix->back()).edge.to;
    if (space->goals.contains(start)) return describe(*space, robot.node_id, std::move(*prefix));
    if (!prefix->empty() && (!graph.nodes.at(start).point.rules.through || !space->measure(*prefix))) {
        return std::unexpected(PlanningError::NoRoute);
    }
    SearchBudget budget(max_expansions);
    const auto lower_bounds = reverse_dijkstra(*space, budget);
    if (!lower_bounds) return std::unexpected(lower_bounds.error());
    const auto tail = a_star(*space, start, *lower_bounds, budget);
    if (!tail) return std::unexpected(tail.error());
    prefix->insert(prefix->end(), tail->begin(), tail->end());
    return describe(*space, robot.node_id, std::move(*prefix));
}

} // namespace traffic_planning_core::routing
