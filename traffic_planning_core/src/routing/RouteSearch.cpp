#include "RouteSearch.hpp"

#include <algorithm>
#include <queue>
#include <tuple>

namespace traffic_planning_core::routing {
namespace {

struct Visit {
    long double priority;
    long double remaining;
    std::string node;
    long double distance;

    bool operator>(const Visit& rhs) const {
        return std::tie(priority, remaining, node) > std::tie(rhs.priority, rhs.remaining, rhs.node);
    }
};

// Обновлённая запись оставляет в очереди устаревшие варианты того же узла.
class Frontier {
public:
    bool relax(const std::string& node, long double distance, long double remaining = 0) {
        auto [it, inserted] = best.try_emplace(node, distance);
        if (!inserted && distance >= it->second) return false;
        it->second = distance;
        queue_.push({distance + remaining, remaining, node, distance});
        return true;
    }

    std::optional<Visit> next() {
        while (!queue_.empty()) {
            auto visit = queue_.top();
            queue_.pop();
            if (visit.distance == best.at(visit.node)) return visit;
        }
        return std::nullopt;
    }

    Distances best;

private:
    std::priority_queue<Visit, std::vector<Visit>, std::greater<>> queue_;
};

using Predecessors = std::map<std::string, std::size_t>;

EdgeIds reconstruct(const TransportNetwork& graph, const Predecessors& path,
                    const std::string& start, std::string node) {
    EdgeIds edges;
    while (node != start) {
        const auto& transition = graph.transitions[path.at(node)];
        edges.insert(edges.end(), transition.edges.rbegin(), transition.edges.rend());
        node = transition.from;
    }
    std::ranges::reverse(edges);
    return edges;
}

} // namespace

std::expected<Distances, PlanningError> reverse_dijkstra(const SearchSpace& space, SearchBudget& budget) {
    Frontier frontier;
    for (const auto& goal : space.goals) frontier.relax(goal, 0);
    while (const auto visit = frontier.next()) {
        if (!budget.consume()) return std::unexpected(PlanningError::SearchLimitReached);
        const auto& node = space.graph.nodes.at(visit->node);
        // Из такого узла можно выехать, но путь к следующей цели не может пройти через него.
        if (!node.point.rules.through && !space.goals.contains(visit->node)) continue;
        for (const auto index : node.incoming_transitions) {
            // Обратный обход сохраняет ограничения и цену исходного направления.
            if (const auto cost = space.cost(index)) {
                frontier.relax(space.graph.transitions[index].from, visit->distance + *cost);
            }
        }
    }
    return std::move(frontier.best);
}

std::expected<EdgeIds, PlanningError> a_star(const SearchSpace& space, const std::string& start,
                                            const Distances& lower_bounds, SearchBudget& budget) {
    if (!lower_bounds.contains(start)) return std::unexpected(PlanningError::NoRoute);
    Frontier frontier;
    frontier.relax(start, 0, lower_bounds.at(start));
    Predecessors path;
    while (const auto visit = frontier.next()) {
        if (space.goals.contains(visit->node)) return reconstruct(space.graph, path, start, visit->node);
        if (!budget.consume()) return std::unexpected(PlanningError::SearchLimitReached);
        const auto& node = space.graph.nodes.at(visit->node);
        if (visit->node != start && !node.point.rules.through) continue;
        for (const auto index : node.outgoing_transitions) {
            const auto& transition = space.graph.transitions[index];
            const auto estimate = lower_bounds.find(transition.to);
            if (estimate == lower_bounds.end()) continue;
            const auto cost = space.cost(index);
            if (cost && frontier.relax(transition.to, visit->distance + *cost, estimate->second)) {
                path[transition.to] = index;
            }
        }
    }
    return std::unexpected(PlanningError::NoRoute);
}

} // namespace traffic_planning_core::routing
