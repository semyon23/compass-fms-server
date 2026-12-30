#include "AssignmentSolver.hpp"

#include "AssignmentPolicy.hpp"
#include "algorithms/MinCostMaxFlow.hpp"

#include <map>
#include <string_view>

namespace mission_planning_core::assignment {
namespace {

using Network = algorithms::MinCostMaxFlow;
using Index = std::map<std::string_view, std::size_t>;

struct Participants {
    Index missions;
    Index robots;
    std::vector<QueueEntry> active;
};

Participants participants(std::span<const QueueEntry> queue, std::span<const estimation::RouteOption> routes) {
    Participants ids;
    for (const auto& route : routes) {
        ids.missions.try_emplace(route.candidate.mission_id);
        ids.robots.try_emplace(route.candidate.robot_id);
    }
    for (const auto& entry : queue) {
        if (auto it = ids.missions.find(entry.mission_id); it != ids.missions.end()) {
            it->second = ids.active.size();
            ids.active.push_back(entry);
        }
    }
    std::size_t ordinal = 0;
    for (auto& [id, index] : ids.robots) index = ordinal++;
    return ids;
}

} // namespace

std::vector<estimation::RouteOption>
AssignmentSolver::solve(std::span<const QueueEntry> queue, std::span<const estimation::RouteOption> routes) const {
    if (routes.empty()) return {};

    const auto ids = participants(queue, routes);
    const AssignmentPolicy policy(ids.active, ids.robots.size(), routes);
    const auto robot_start = ids.active.size();
    const auto source = robot_start + ids.robots.size();
    const auto sink = source + 1;
    Network network(sink + 1);
    for (std::size_t m = 0; m < ids.active.size(); ++m)
        network.add_edge(source, m, 1, policy.mission_cost(m));
    for (std::size_t r = 0; r < ids.robots.size(); ++r)
        network.add_edge(robot_start + r, sink, 1, 0);

    std::vector<Network::Edge> edges;
    edges.reserve(routes.size());
    for (const auto& route : routes) {
        const auto m = ids.missions.at(route.candidate.mission_id);
        const auto r = ids.robots.at(route.candidate.robot_id);
        edges.push_back(network.add_edge(m, robot_start + r, 1, policy.route_cost(m, r, route.best_case())));
    }

    network.solve(source, sink);
    std::vector<estimation::RouteOption> selected;
    for (std::size_t i = 0; i < edges.size(); ++i)
        if (network.flow(edges[i])) selected.push_back(routes[i]);
    return selected;
}

} // namespace mission_planning_core::assignment
