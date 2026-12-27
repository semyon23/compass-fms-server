#include "traffic/admission/ExitApproach.hpp"
#include "traffic/JointPassage.hpp"

namespace traffic {
namespace {
bool side_exit(const Graph& graph, const ProtectedRoute& base, const ProtectedRoute& side) {
    return side.robot != base.robot && side.map == graph.map_id && side.version == graph.version &&
        side.edges.size() == JointPassage::exit_edges && side.nodes.size() == side.edges.size() + 1 &&
        side.reached < side.edges.size() && side.nodes.front() != side.nodes.back();
}

// Оба пути пересекаются только на развилке. Не применяем это правило
// к попутному движению, встречному ребру или уже освобождённому узлу.
bool separate_arms(const ProtectedRoute& side, std::span<const std::uint32_t> path) {
    return !std::ranges::contains(path, side.nodes.front()) &&
           !std::ranges::contains(path, side.nodes.back());
}
} // namespace

std::optional<ExitApproach> ExitApproach::find(
        const Graph& graph, routing::Router& router, const GrantWindow& window,
        const TrafficPassages& claims, std::span<const TrafficOccupant> fleet,
        std::span<const ProtectedRoute> held, const ProtectedRoute& base,
        const ProtectedRoute& wanted, std::string_view blocker, const ReadExit& read) {
    if (!read || base.nodes.size() != base.edges.size() + 1 || base.reached != base.edges.size() ||
        wanted.map != base.map || wanted.version != base.version || wanted.reached != base.reached ||
        wanted.nodes.size() != wanted.edges.size() + 1 ||
        base.map != graph.map_id || base.version != graph.version || base.key != wanted.key ||
        base.robot != wanted.robot || wanted.nodes.size() <= base.nodes.size() ||
        !std::ranges::equal(std::span(wanted.nodes).first(base.nodes.size()), base.nodes)) return {};

    const auto obstacle = wanted.nodes[base.nodes.size()];
    const auto blocked = [&](const TrafficOccupant& robot) {
        return robot.robot == blocker && robot.map == graph.map_id && robot.stationary &&
            !robot.has_mission && robot.node == graph.nodes.at(obstacle).id;
    };
    const auto side = [&](const auto& route) { return side_exit(graph, base, route); };
    if (!std::ranges::any_of(fleet, blocked) || !std::ranges::any_of(held, side)) return {};

    // Строим путь к прежней цели. Разрешение ищем только до первого
    // безопасного места ожидания за поперечным перекрёстком.
    auto path = router.route(base.nodes.back(), std::span(wanted.nodes).last(1),
        [obstacle](auto, auto to) { return to != obstacle; }, 4'000);
    if (!path || path->edges.empty() || !window.is_junction(path->nodes[1])) return {};
    const auto nodes = std::span(path->nodes);
    const auto& crossing = graph.nodes[nodes[1]].id;
    if (!claims.transit_only(graph.map_id, crossing)) return {};

    for (const auto& exit : held) {
        if (!side(exit) || !separate_arms(exit, nodes)) continue;
        const auto x = exit.nodes[1];
        const auto at = static_cast<std::size_t>(std::ranges::find(nodes, x) - nodes.begin());
        if (at <= 1 || at >= path->edges.size() || !window.is_junction(x) ||
            window.is_junction(exit.nodes.back())) continue;
        const auto status = read(exit);
        if (status == ExitStatus::Unknown) continue;

        // До State старый horizon соседа можно исключить только для оценки.
        // В проверке фактических резервов остаются все роботы.
        const std::string_view replaced = status == ExitStatus::AwaitingState ? exit.robot : std::string_view{};
        const auto clear = [&](auto node) {
            return claims.can_wait(graph.map_id, graph.nodes[node].id, base.robot, replaced);
        };
        const auto stop = window.junction_end(std::span(base.nodes).last(1), nodes, at - 1, false,
            [&](auto i) { return clear(nodes[i]); });
        if (!stop || !*stop || *stop >= at) continue;
        if (!FixedRouteGate{}.detour_approach_clear(graph, fleet, held, base, *path, *stop, clear)) continue;
        return ExitApproach{{std::move(*path), *stop}, exit.robot, status};
    }
    return {};
}
} // namespace traffic
