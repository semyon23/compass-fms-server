#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/TrafficPassages.hpp"

#include <algorithm>
#include <optional>
#include <span>
#include <string_view>

namespace traffic {

// through — от остановки первого до проверенного выхода включительно.
// Проверяем возможный подъезд второго. Команду ему здесь не выдаём.
inline std::optional<std::uint32_t> opposing_wait_point(
    const Graph& graph, const GrantWindow& window, const TrafficPassages& claims,
    std::span<const TrafficOccupant> occupants, std::span<const ProtectedRoute> held,
    std::string_view first, const IntersectionApproach& through, std::string_view second,
    std::span<const std::string> tail, const DetourObservation& state) {
    const auto a = std::ranges::find(held, first, &ProtectedRoute::robot);
    const auto b = std::ranges::find(held, second, &ProtectedRoute::robot);
    const auto path = through.nodes;
    if (a == held.end() || b == held.end() || a == b || a->nodes.empty() || b->nodes.empty() ||
        a->reached != a->edges.size() || b->reached >= b->edges.size() ||
        a->map != graph.map_id || b->map != graph.map_id ||
        a->version != graph.version || b->version != graph.version ||
        !state.fresh || !state.moving_order || state.moving_order->map_version != graph.version ||
        state.confirmed_exit_edges != b->edges.size() - b->reached ||
        path.size() < 3 || path.size() != through.edges.size() + 1 || path.front() != a->nodes.back() ||
        through.edges.size() > GrantWindow::intersection_lookahead) return {};

    // До первого общего узла должно оставаться хотя бы одно невыданное
    // ребро подъезда. У самого входа действует обычная встречная очередь.
    auto approach = *b;
    const auto limit = std::min(tail.size(), GrantWindow::intersection_lookahead);
    for (std::size_t i = 0; i + 1 < limit; ++i) {
        const auto edge = graph.edge_index.find(tail[i]);
        if (edge == graph.edge_index.end()) return {};
        const auto& lane = graph.edges[edge->second];
        if (lane.from != approach.nodes.back()) return {};
        const auto common = std::ranges::find(path, lane.to);
        if (common == path.end()) {
            approach.edges.push_back(edge->second);
            approach.nodes.push_back(lane.to);
            continue;
        }
        // Нужна именно встречная полоса, а не пересечение в одной точке.
        const auto stop = lane.from;
        if (i == 0 || common == path.begin() || common + 1 == path.end() ||
            window.is_junction(stop) || !claims.can_wait(graph.map_id, graph.nodes[stop].id, second)) return {};
        const auto reverse = graph.edge_index.find(tail[i + 1]);
        if (reverse == graph.edge_index.end() || graph.edges[reverse->second].from != lane.to ||
            graph.edges[reverse->second].to != *(common - 1)) return {};

        // Оба пути обязаны быть совместимы даже при остановке первого робота.
        const FixedRouteGate gate;
        std::vector<ProtectedRoute> trial(held.begin(), held.end());
        auto& lead = trial[a - held.begin()];
        lead.nodes.insert(lead.nodes.end(), path.begin() + 1, path.end());
        lead.edges.insert(lead.edges.end(), through.edges.begin(), through.edges.end());
        if (!gate.check(graph, occupants, held, lead).granted ||
            !gate.check(graph, occupants, trial, approach).granted) return {};
        return stop;
    }
    return {};
}

} // namespace traffic
