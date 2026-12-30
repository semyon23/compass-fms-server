#include "RouteSearch.hpp"
#include "motion/Continuation.hpp"

#include <algorithm>
#include <queue>
#include <tuple>

namespace traffic_planning_core::routing {
namespace {

template<class Key>
struct Visit {
    long double priority;
    long double remaining;
    Key node;
    long double distance;

    bool operator>(const Visit& rhs) const {
        return std::tie(priority, remaining, node) > std::tie(rhs.priority, rhs.remaining, rhs.node);
    }
};

// Обновлённая запись оставляет в очереди устаревшие варианты того же узла.
template<class Key>
class Frontier {
public:
    bool relax(const Key& node, long double distance, long double remaining = 0) {
        auto [it, inserted] = best.try_emplace(node, distance);
        if (!inserted && distance >= it->second) return false;
        it->second = distance;
        queue_.push({distance + remaining, remaining, node, distance});
        return true;
    }

    std::optional<Visit<Key>> next() {
        while (!queue_.empty()) {
            auto visit = queue_.top();
            queue_.pop();
            if (visit.distance == best.at(visit.node)) return visit;
        }
        return std::nullopt;
    }

    std::map<Key, long double, std::less<>> best;

private:
    std::priority_queue<Visit<Key>, std::vector<Visit<Key>>, std::greater<>> queue_;
};

// Два входа в один узел могут требовать разных поворотов перед выездом.
// При известном подходе к старту вернуться в него с другой стороны можно и без профиля.
struct Arrival {
    std::string node;
    std::optional<std::size_t> transition{};
    auto operator<=>(const Arrival&) const = default;
};

struct Step {
    Arrival previous;
    std::size_t transition;
    double heading_rad;
};

using Predecessors = std::map<Arrival, Step>;

EdgeIds reconstruct(const TransportNetwork& graph, const Predecessors& path, Arrival current) {
    EdgeIds edges;
    while (path.contains(current)) {
        const auto& step = path.at(current);
        const auto& transition = graph.transitions[step.transition];
        edges.insert(edges.end(), transition.edges.rbegin(), transition.edges.rend());
        current = step.previous;
    }
    std::ranges::reverse(edges);
    return edges;
}

} // namespace

std::expected<Distances, PlanningError> reverse_dijkstra(const SearchSpace& space, SearchBudget& budget) {
    Frontier<std::string> frontier;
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

std::expected<bool, PlanningError> SearchSpace::can_finish(const NetworkNode& node, double heading_rad) const {
    if (!goals.contains(node.point.id)) return false;
    if (!footprint) return true;
    const auto stop = stop_area(node.point, heading_rad);
    if (!stop) return std::unexpected(PlanningError::InvalidGeometry);
    return motion::holding_position(graph, node.point.id, *stop, {}, {}) == StopReason::Candidate;
}

std::expected<EdgeIds, PlanningError> a_star(const SearchSpace& space, const std::string& start,
                                            const Distances& lower_bounds, SearchBudget& budget,
                                            double start_heading_rad, const std::string* incoming) {
    if (!lower_bounds.contains(start)) return std::unexpected(PlanningError::NoRoute);
    Frontier<Arrival> frontier;
    const Arrival origin{start};
    frontier.relax(origin, 0, lower_bounds.at(start));
    Predecessors path;
    auto failure = PlanningError::NoRoute;
    while (const auto visit = frontier.next()) {
        const auto& arrival = visit->node;
        const auto& node = space.graph.nodes.at(arrival.node);
        const auto* previous = arrival == origin ? nullptr : &path.at(arrival);
        const double heading = previous ? previous->heading_rad : start_heading_rad;
        const auto* approach = previous ? &space.graph.transitions[previous->transition].edges.back() : incoming;
        const auto finish = space.can_finish(node, heading);
        if (!finish) return std::unexpected(finish.error());
        if (*finish) return reconstruct(space.graph, path, arrival);
        if (!budget.consume()) return std::unexpected(PlanningError::SearchLimitReached);
        if (arrival != origin && !node.point.rules.through) continue;
        for (const auto index : node.outgoing_transitions) {
            const auto& transition = space.graph.transitions[index];
            const auto estimate = lower_bounds.find(transition.to);
            if (estimate == lower_bounds.end()) continue;
            const auto& first = space.graph.edges.at(transition.edges.front());
            if (motion::turn(space.graph, approach, first) == motion::Turn::Forbidden) continue;
            const auto step = space.traverse(arrival.node, transition.edges, heading);
            if (!step) {
                if (step.error() != PlanningError::NoRoute) failure = step.error();
                continue;
            }
            Arrival next{transition.to};
            if (space.footprint || incoming) next.transition = index;
            if (frontier.relax(next, visit->distance + step->metrics.cost(), estimate->second)) {
                path.insert_or_assign(next, Step{arrival, index, step->heading_rad});
            }
        }
    }
    return std::unexpected(failure);
}

} // namespace traffic_planning_core::routing
