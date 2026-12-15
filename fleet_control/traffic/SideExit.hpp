#pragma once

#include "traffic/FixedRouteGate.hpp"

#include <algorithm>
#include <array>

namespace traffic {

// Пробуем ближайшую боковую точку, если исходная цель уже защищена
// чужой base. В команду попадёт только префикс до этой точки.
inline std::optional<routing::Approach> side_exit_approach(
    const Graph& graph, routing::Router& router, const GrantWindow& window,
    std::span<const TrafficOccupant> occupants, std::span<const ProtectedRoute> held,
    const ProtectedRoute& wanted, const GateResult& direct, const FixedRouteGate::CanWait& can_wait) {
    if (direct.granted || direct.detour || direct.wait || direct.blocking_robot.empty()) return std::nullopt;
    const auto base = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    const auto blocker = std::ranges::find(held, direct.blocking_robot, &ProtectedRoute::robot);
    if (base == held.end() || blocker == held.end() || base->nodes.empty() || blocker->nodes.empty() ||
        base->reached != base->edges.size() || wanted.nodes.size() <= base->nodes.size() + 1 ||
        blocker->map != graph.map_id || blocker->version != graph.version ||
        blocker->nodes.back() != wanted.nodes.back()) return std::nullopt;

    const auto start = base->nodes.back();
    const auto junction = wanted.nodes[base->nodes.size()];
    const auto straight = wanted.nodes[base->nodes.size() + 1];
    const auto goal = wanted.nodes.back();
    if (!window.is_junction(junction)) return std::nullopt;

    std::vector<GrantWindow::PeerApproach> peers;
    for (const auto& peer : held) {
        if (peer.robot == wanted.robot || peer.map != graph.map_id) continue;
        if (peer.version != graph.version || peer.nodes.empty()) return std::nullopt;
        // Считаем, что сосед уже у конца своей base. Его прогнозное
        // перемещение не используется для освобождения резервов.
        peers.push_back({peer.nodes.back(), 0});
    }

    const auto direct_time = router.path_seconds(std::span(wanted.edges).subspan(base->edges.size()));
    const auto extra_time = DetourTiming::max_exit_wait / 1'000.0;
    const auto first_edge = wanted.edges[base->edges.size()];
    const FixedRouteGate gate;
    std::optional<routing::Approach> best;
    for (std::size_t edge = 0; edge < graph.edges.size(); ++edge) {
        const auto& turn = graph.edges[edge];
        if (turn.from != junction || turn.to == straight || turn.to == goal ||
            window.is_junction(turn.to) || std::ranges::find(base->nodes, turn.to) != base->nodes.end()) continue;
        const std::array nodes{start, junction, turn.to};
        const std::array edges{first_edge, static_cast<std::uint32_t>(edge)};
        if (!window.clears_before_peers(nodes, edges, peers) || !can_wait(turn.to)) continue;

        auto prefix = *base;
        prefix.nodes.insert(prefix.nodes.end(), nodes.begin() + 1, nodes.end());
        prefix.edges.insert(prefix.edges.end(), edges.begin(), edges.end());
        if (!gate.check(graph, occupants, held, prefix).granted) continue;

        // В horizon остаётся маршрут к прежней цели без возврата на
        // перекрёсток. После State на остановке он проверится заново.
        auto suffix = router.route(turn.to, std::span(&goal, 1),
            [&](std::uint32_t, std::uint32_t to) { return to != junction && to != start; });
        if (!suffix) continue;
        const auto total = router.path_seconds(edges) + suffix->seconds;
        if (total > direct_time + extra_time || (best && total >= best->route.seconds)) continue;

        routing::Route route{{start, junction}, {first_edge, static_cast<std::uint32_t>(edge)}, total};
        route.nodes.insert(route.nodes.end(), suffix->nodes.begin(), suffix->nodes.end());
        route.edges.insert(route.edges.end(), suffix->edges.begin(), suffix->edges.end());
        best = routing::Approach{std::move(route), edges.size()};
    }
    return best;
}

} // namespace traffic
