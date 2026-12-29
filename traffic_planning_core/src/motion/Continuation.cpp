#include "motion/Continuation.hpp"

#include <algorithm>
#include <span>

namespace traffic_planning_core::motion {

bool returns_from_tip(const TransportNetwork& graph, const ExecutionState& path, std::size_t end) {
    if (!end || end >= path.edges.size()) return false;
    const auto& incoming = graph.edges.at(path.edges[end - 1]);
    const auto& outgoing = graph.edges.at(path.edges[end]);
    return incoming.lane == outgoing.lane && graph.nodes.at(incoming.edge.to).neighbours.size() == 1;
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
