#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GroupPassage.hpp"
#include <cmath>

namespace traffic {

inline bool clear_after_exit(const Graph& graph, std::span<const TrafficOccupant> occupants,
    std::span<const ProtectedRoute> held, const ProtectedRoute& direct, const ProtectedRoute& exit) {
    const auto owner = std::ranges::find(held, exit.robot, &ProtectedRoute::robot);
    if (owner == held.end() || owner->key != exit.key) return false;
    // Сначала проверяем выезд по реальным резервам. Только на копии
    // помещаем соседа в конец проверенной base, сохраняя его габарит.
    const FixedRouteGate gate;
    if (!gate.check(graph, occupants, held, exit).granted) return false;
    std::vector after(held.begin(), held.end());
    std::vector fleet(occupants.begin(), occupants.end());
    auto& stop = after[owner - held.begin()];
    stop.nodes = {exit.nodes.back()};
    stop.edges.clear();
    stop.reached = 0;
    auto& robot = *std::ranges::find(fleet, exit.robot, &TrafficOccupant::robot);
    robot.node = graph.nodes[stop.nodes.front()].id;
    robot.pose.reset();
    return gate.check(graph, fleet, after, direct).granted;
}

// Сравниваем только два проверенных предложения на одном снимке.
// Первый робот собирается объезжать, второй может освободить прямой путь.
inline std::optional<Time> clear_before_detour(const Graph& graph, const routing::Router& router,
    std::span<const TrafficOccupant> occupants, std::span<const ProtectedRoute> held,
    const ProtectedRoute& direct, const routing::Route& detour, const ProtectedRoute& exit,
    const JunctionBid& turning, const JunctionBid& leaving) {
    if (direct.reached >= direct.edges.size() || detour.nodes.empty() ||
        exit.robot == direct.robot || exit.reached >= exit.edges.size() ||
        direct.nodes.back() != detour.nodes.back() || direct.nodes[direct.reached] != detour.nodes.front() ||
        leaving.stop_at > DetourTiming::max_exit_wait - passage_margin) return std::nullopt;
    const auto path = std::span(direct.nodes).subspan(direct.reached + 1);
    const auto owner = std::ranges::find(held, exit.robot, &ProtectedRoute::robot);
    if (owner == held.end() || owner->edges.size() != owner->reached ||
        owner->key != exit.key || owner->reached != exit.reached ||
        !std::ranges::contains(path, owner->nodes.back())) return std::nullopt;

    // Учитываем время до одной цели и задержку второго у общего узла.
    // Уступающий тоже должен выиграть. При близком итоге оставляем очередь.
    const auto seconds = router.path_seconds(std::span(direct.edges).subspan(direct.reached));
    const auto saving = (detour.seconds - seconds) * 1'000;
    const auto gain = saving - leaving.stop_at - passage_margin;
    if (!std::isfinite(gain) || gain <= 0) return std::nullopt;
    const auto common = std::ranges::find_first_of(leaving.junctions, turning.junctions,
        std::ranges::equal_to{}, &JunctionVisit::node, &JunctionVisit::node);
    if (common == leaving.junctions.end()) return std::nullopt;
    const auto delay = std::max(0.0, static_cast<double>(turning.stop_at) + passage_margin - common->entry);
    if (gain + delay <= passage_tie) return std::nullopt;

    if (!clear_after_exit(graph, occupants, held, direct, exit)) return std::nullopt;
    // Срок включает и ожидание State, и движение. Никогда не тратим больше выигрыша.
    return static_cast<Time>(std::min<double>(saving, DetourTiming::max_exit_wait));
}

} // namespace traffic
