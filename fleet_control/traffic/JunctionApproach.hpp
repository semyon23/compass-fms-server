#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/TrafficPassages.hpp"

#include <algorithm>
#include <ranges>

namespace traffic {

// P → X → Y. Остановка в X допустима, если все боковые тупики свободны.
// Встречный путь Y → X → P уже закрыт нашим роботом в P. Уступаем
// встречному, если его base дошла до въезда в Y или мы не видим его base.
inline bool junction_access_clear(
    const Graph& graph, const GrantWindow& window, const TrafficPassages& claims,
    std::span<const TrafficOccupant> fleet, std::ranges::forward_range auto&& held,
    const ProtectedRoute& base, std::uint32_t stop, std::uint32_t crossing) {
    if (base.nodes.empty() || base.map != graph.map_id || base.version != graph.version ||
        stop >= graph.nodes.size() || crossing >= graph.nodes.size() ||
        base.nodes.back() >= graph.nodes.size()) return false;
    const auto from = base.nodes.back();
    const auto& id = graph.nodes[stop].id;
    if (!claims.can_wait_following(base.map, id, base.robot,
            {graph.nodes[crossing].id, graph.nodes[from].id})) return false;
    const auto others = claims.other_owners(base.map, id, base.robot);
    if (!others) return false;
    for (auto robot : *others) {
        if (robot.empty()) continue;
        const auto it = std::ranges::find(held, robot, &ProtectedRoute::robot);
        if (it == std::ranges::end(held)) return false;
        const auto& peer = *it;
        if (peer.map != base.map || peer.version != graph.version || peer.reached >= peer.nodes.size() ||
            peer.nodes.back() >= graph.nodes.size() || window.at_entry(peer.nodes.back(), crossing)) return false;
    }
    const auto vacant = [&](auto side) {
        const auto& name = graph.nodes[side].id;
        return claims.can_wait(base.map, name, base.robot) &&
            std::ranges::none_of(fleet, [&](const auto& o) { return o.map == base.map && o.node == name; }) &&
            std::ranges::none_of(held, [&](const auto& r) {
                return r.map == base.map && r.reached < r.nodes.size() &&
                    std::ranges::contains(std::span(r.nodes).subspan(r.reached), side);
            });
    };
    if (!base.edges.empty()) return window.access_before_junction(from, stop, crossing, vacant);

    // На старте шага проверяем и чужие horizon. В X никто не должен ехать.
    // В Y допускаем только робота, который уже прошёл X и продолжает выезд.
    if (!claims.can_wait(base.map, id, base.robot)) return false;
    const auto peers = claims.other_owners(base.map, graph.nodes[crossing].id, base.robot);
    if (!peers) return false;
    const auto leader = std::ranges::find_if(held, [&](const auto& r) {
        return r.map == base.map && r.version == base.version && r.robot != base.robot &&
            r.reached > 0 && r.reached < r.edges.size() && r.edges.size() + 1 == r.nodes.size() &&
            r.nodes[r.reached - 1] == stop && r.nodes[r.reached] == crossing;
    });
    if (leader == std::ranges::end(held)) return false;
    for (auto robot : *peers)
        if (!robot.empty() && robot != (*leader).robot) return false;
    return window.exit_from_spur(from, stop, crossing, vacant);
}

// P → X → Y → Z. В base добавляем только X. Резерв соседа на Y сохраняем.
inline std::optional<ProtectedRoute> junction_approach(
    const Graph& graph, const GrantWindow& window, const TrafficPassages& claims,
    std::span<const TrafficOccupant> fleet, std::span<const ProtectedRoute> held,
    const ProtectedRoute& wanted, const GateResult& gate, const DetourTiming& timing,
    const FixedRouteGate::CanWait& admitted) {
    if (gate.detour || gate.wait || gate.first_approach || gate.blocking_robot.empty() ||
        wanted.map != graph.map_id || wanted.version != graph.version || !timing.observe || !admitted) return {};
    const auto base = std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
    const auto lead = std::ranges::find(held, gate.blocking_robot, &ProtectedRoute::robot);
    if (base == held.end() || lead == held.end() || lead == base || base->nodes.empty() ||
        base->key != wanted.key || base->terminal_parking || base->edges.size() + 1 != base->nodes.size() ||
        base->reached != base->nodes.size() - 1 || wanted.reached != base->reached ||
        lead->map != wanted.map || lead->version != graph.version ||
        lead->reached >= lead->edges.size() || lead->edges.size() + 1 != lead->nodes.size()) return {};

    const auto n = base->nodes.size();
    if (gate.free_nodes != n + 1 || gate.released_nodes > n + 1 || wanted.nodes.size() < n + 3 ||
        wanted.edges.size() + 1 != wanted.nodes.size() ||
        !std::ranges::equal(base->nodes, std::span(wanted.nodes).first(n)) ||
        !std::ranges::equal(base->edges, std::span(wanted.edges).first(n - 1))) return {};
    const auto stop = wanted.nodes[n], crossing = wanted.nodes[n + 1];
    if (!junction_access_clear(graph, window, claims, fleet, held, *base, stop, crossing)) return {};

    const auto state = timing.observe(*lead);
    if (!state.moving_order || state.moving_order->map_version != graph.version ||
        !state.confirmed_exit_edges || state.confirmed_exit_edges > lead->edges.size() - lead->reached) return {};

    // Учитываем только рёбра, которые сосед подтвердил в State.
    const auto tail = std::span(lead->nodes).subspan(lead->reached);
    const auto confirmed = tail.first(state.confirmed_exit_edges + 1);
    const auto at = std::ranges::find(confirmed, crossing);
    if (at == confirmed.end() || at + 1 == confirmed.end()) return {};

    if (base->edges.empty()) {
        // Разрешаем только P → X. Лидер уже прошёл X → Y, подтвердил Y → Z
        // и, если Z — перекрёсток, подтвердил также выезд из Z.
        if (!gate.granted || gate.block != GateResult::Block::Node || gate.released_nodes != n + 1 ||
            !lead->reached || at != confirmed.begin() || !state.fresh ||
            lead->edges[lead->reached - 1] != wanted.edges[n] ||
            lead->edges[lead->reached] != wanted.edges[n + 1] ||
            std::ranges::contains(tail, stop) || std::ranges::count(tail, crossing) != 1 ||
            (window.is_junction(at[1]) && confirmed.size() < 3)) return {};
    }

    if (at[1] == wanted.nodes[n + 2]) {
        // Общий выезд Y → Z. Сохраняем прежнее требование к свежести State.
        if (at != confirmed.begin() || !state.fresh) return {};
    } else {
        // Сосед подтвердил другой выезд. X должен оставаться доступным,
        // даже если сосед остановится до Y. Время проезда не прогнозируем.
        if (gate.block != GateResult::Block::Node || !gate.granted || gate.released_nodes != n + 1 ||
            at[1] == stop || std::ranges::count(tail, crossing) != 1 ||
            !claims.can_wait(base->map, graph.nodes[stop].id, base->robot)) return {};
    }

    // Проверяем реальные габариты, рёбра и резервы, включая выезд лидера.
    auto next = *base;
    next.nodes.push_back(stop);
    next.edges.push_back(wanted.edges[n - 1]);
    if (!FixedRouteGate{}.check(graph, fleet, held, next).granted || !admitted(stop)) return {};
    return next;
}

} // namespace traffic
