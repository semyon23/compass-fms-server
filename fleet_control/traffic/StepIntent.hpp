#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GroupPassage.hpp"

namespace traffic {

// Оба пути начинаются перед одним перекрёстком. Считаем до первого
// подтверждаемого узла за общей частью, даже если base тянется дальше.
struct StepOrder {
    Time ready_first; // Сколько потеряет сосед, если выдать проезд сейчас.
    Time peer_first;  // Сколько простоит готовый робот при обратном порядке.

    // Потери различаются меньше чем на допуск — оставляем старшинство.
    bool prefer_peer(GrantRank ready, GrantRank peer) const {
        if (ready.score != peer.score) return false;
        if (ready_first - peer_first > passage_tie) return true;
        return peer_first - ready_first <= passage_tie && peer > ready;
    }

    Time review_ms() const {
        const auto gain = ready_first - peer_first;
        if (gain <= passage_tie) return 0;
        return std::min(gain - passage_tie, GrantWindow::renew_before);
    }
};

inline std::optional<StepOrder> step_order(const GrantWindow& window,
    IntersectionApproach ready, IntersectionApproach peer) {
    const auto valid = [](const auto& p) {
        return p.edges.size() >= 2 && p.edges.size() <= GrantWindow::intersection_lookahead &&
            p.nodes.size() == p.edges.size() + 1;
    };
    if (!valid(ready) || !valid(peer) || ready.to_boundary != 0 ||
        peer.to_boundary < 0 || peer.to_boundary > GrantWindow::renew_before ||
        ready.nodes[1] != peer.nodes[1] || !window.is_junction(ready.nodes[1])) return {};

    // У каждого должен быть свой выезд. Два пути с повторным пересечением
    // или с остановкой на общем участке оставляем групповой очереди.
    std::size_t end = 2;
    while (end < std::min(ready.nodes.size(), peer.nodes.size()) &&
           ready.nodes[end] == peer.nodes[end]) ++end;
    const auto clear = [end](auto a, auto b) {
        return end < a.size() && !std::ranges::contains(b, a.front()) &&
            std::ranges::none_of(a.subspan(end), [&](auto v) { return std::ranges::contains(b, v); });
    };
    if (!clear(ready.nodes, peer.nodes) || !clear(peer.nodes, ready.nodes)) return {};
    const auto a = window.remaining_time(ready.edges.first(end), {0, 1.0});
    const auto b = window.remaining_time(peer.edges.first(end), {0, 1.0});
    if (a == kForever || b >= kForever - peer.to_boundary) return {};
    // Пока сосед доезжает до цели, оба робота могут двигаться одновременно.
    return StepOrder{std::max<Time>(0, a - peer.to_boundary), peer.to_boundary + b};
}

// Примеряем только ближайший выезд по плану соседа. Существующую base
// копируем целиком. В таблицу резервов и в очередь команд копия не попадает.
inline std::optional<StepOrder> preview_step(const Graph& graph, const GrantWindow& window,
    std::span<const TrafficOccupant> fleet, std::span<const ProtectedRoute> held,
    const ProtectedRoute& ready, const ProtectedRoute& base, Time eta,
    std::span<const std::string> nodes, std::span<const std::string> edges, const auto& can_stop) {
    if (ready.robot == base.robot || ready.map != graph.map_id || base.map != graph.map_id ||
        ready.version != graph.version || base.version != graph.version || base.nodes.empty() ||
        base.nodes.size() != base.edges.size() + 1 || base.reached >= base.nodes.size() ||
        base.terminal_parking || base.nodes.back() >= graph.nodes.size() ||
        ready.reached >= ready.edges.size() || ready.nodes.size() != ready.edges.size() + 1 ||
        ready.nodes[ready.reached + 1] >= graph.nodes.size() ||
        nodes.size() != edges.size() + 1 || edges.size() < 2 ||
        graph.nodes.at(base.nodes.back()).id != nodes.front() ||
        graph.nodes.at(ready.nodes[ready.reached + 1]).id != nodes[1]) return {};
    auto trial = base;
    const auto start = base.edges.size();
    for (std::size_t i = 0; i < std::min(edges.size(), GrantWindow::intersection_lookahead); ++i) {
        const auto id = graph.edge_index.find(edges[i]);
        if (id == graph.edge_index.end()) return {};
        const auto& edge = graph.edges[id->second];
        if (edge.from != trial.nodes.back() || graph.nodes[edge.to].id != nodes[i + 1] ||
            std::ranges::contains(std::span(trial.nodes).subspan(start), edge.to)) return {};
        trial.nodes.push_back(edge.to);
        trial.edges.push_back(id->second);
        if (window.is_junction(edge.to)) continue;
        const auto order = step_order(window,
            {std::span(ready.nodes).subspan(ready.reached), std::span(ready.edges).subspan(ready.reached), 0},
            {std::span(trial.nodes).subspan(start), std::span(trial.edges).subspan(start), eta});
        if (!order || !FixedRouteGate{}.check(graph, fleet, held, trial).granted ||
            !can_stop(edge.to, i + 1 == edges.size())) return {};
        return order;
    }
    return {};
}

} // namespace traffic
