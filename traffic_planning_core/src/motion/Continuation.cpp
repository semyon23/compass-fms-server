#include "motion/Continuation.hpp"

#include <algorithm>
#include <span>

namespace traffic_planning_core::motion {

Turn turn(const TransportNetwork& graph, const std::string* incoming, const NetworkEdge& outgoing) {
    if (!incoming || graph.edges.at(*incoming).lane != outgoing.lane) return Turn::Through;
    const auto& node = graph.nodes.at(outgoing.edge.from);
    const auto rule = node.point.rules.u_turn;
    const bool allowed = rule == Permission::Allowed ||
                         (rule == Permission::Automatic && node.neighbours.size() == 1);
    return allowed && node.allows_stop() ? Turn::Return : Turn::Forbidden;
}

bool returns_on_lane(const TransportNetwork& graph, const ExecutionState& path, std::size_t end) {
    if (!end || end >= path.edges.size()) return false;
    return turn(graph, &path.edges[end - 1], graph.edges.at(path.edges[end])) == Turn::Return;
}

bool replace_suffix(ExecutionState& path, const std::vector<std::string>& edges) {
    const auto previous = std::span(path.edges).subspan(path.base_end);
    if (std::ranges::equal(previous, edges)) return true;
    if (path.command_pending || path.pending_extension ||
        path.station_visits.upper_bound(path.base_end) != path.station_visits.end() ||
        std::ranges::any_of(path.operations, [&](const auto& op) { return op.visit > path.base_end; })) return false;

    // Номер закрытого ребра принадлежит старому пути. Закрытое направление сохраняется при перестроении.
    if (path.surroundings) {
        auto& blocked = path.surroundings->first_blocked_edge;
        if (blocked && *blocked >= path.base_end) {
            if (std::ranges::find(edges, path.edges.at(*blocked)) != edges.end()) return false;
            blocked.reset();
        }
    }
    path.edges.resize(path.base_end);
    path.edges.insert(path.edges.end(), edges.begin(), edges.end());
    return true;
}

} // namespace traffic_planning_core::motion
