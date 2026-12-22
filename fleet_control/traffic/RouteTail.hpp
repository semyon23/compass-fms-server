#pragma once

#include "traffic/FixedRouteGate.hpp"
#include <algorithm>
#include <cmath>
#include <span>

namespace traffic {

struct TailCost {
    Time drive{}, penalty{}; // мс. Штраф не меняет момент освобождения участка.
    double metres{};
};

// Начало и конец берём из одного варианта. Проверяем и направление каждого ребра.
inline std::optional<TailCost> tail_cost(const Graph& graph, const GrantWindow& window,
    std::span<const std::uint32_t> nodes, std::span<const std::uint32_t> edges) {
    if (edges.empty() || nodes.size() != edges.size() + 1 || nodes.front() >= graph.nodes.size()) return {};
    TailCost out;
    double penalty = 0;
    for (std::size_t k = 0; k < edges.size(); ++k) {
        if (edges[k] >= graph.edges.size()) return {};
        const auto& edge = graph.edges[edges[k]];
        if (edge.from != nodes[k] || edge.to != nodes[k+1] || edge.to >= graph.nodes.size() ||
            edge.max_speed.value_or(1) <= 0 || edge.cost < 0) return {};
        out.metres += edge.length;
        penalty += edge.cost;
    }
    if (!std::isfinite(out.metres) || !std::isfinite(penalty) || penalty * 1000 >= kForever) return {};
    out.penalty = static_cast<Time>(std::ceil(penalty * 1000));
    out.drive = window.remaining_time(edges, {0, 1.});
    if (out.drive >= kForever - out.penalty) return {};
    return out;
}

// Учитываем только непрерывный возврат от конца base. Совпадающую часть
// двух путей второй раз оплачивать не нужно.
inline std::span<const std::uint32_t> extra_return_edges(
    const ProtectedRoute& base, std::span<const std::uint32_t> current, const routing::Route& via) {
    auto back = std::size_t{0};
    while (back < via.edges.size() && back + 1 < base.nodes.size() &&
           via.nodes[back + 1] == base.nodes[base.nodes.size() - 2 - back]) ++back;
    auto common = std::size_t{0};
    while (common < back && common + 1 < current.size() &&
           via.nodes[common + 1] == current[common + 1]) ++common;
    return std::span(via.edges).subspan(common, back - common);
}

// Последнее подтверждённое ребро ведущего совпадает с направлением входа.
inline bool follows_at(const ProtectedRoute& path, std::size_t next, const ProtectedRoute& leader) {
    return leader.map == path.map && leader.version == path.version &&
        next && next < path.nodes.size() && leader.reached && leader.reached < leader.nodes.size() &&
        leader.nodes[leader.reached] == path.nodes[next] &&
        leader.nodes[leader.reached - 1] == path.nodes[next - 1];
}

} // namespace traffic
