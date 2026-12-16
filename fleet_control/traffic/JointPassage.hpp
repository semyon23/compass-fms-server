#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/TrafficPassages.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace traffic {

// Ключ включает миссию, попытку Add и шаг. Смена встречного робота
// не даёт ещё один цикл ожидания на той же границе.
struct JointBoundary {
    std::string key;
    std::uint32_t version{}, revision{};
    bool operator==(const JointBoundary&) const = default;

    bool defer_once(const JointBoundary& at) {
        if (*this == at) return false;
        *this = at;
        return true;
    }
};

// Подсказка ровно на следующий проход. Сама по себе движения не разрешает.
struct JointApproach {
    JointBoundary owner;
    std::uint64_t epoch;
    std::string peer, key;
    std::uint32_t revision;
    routing::Approach approach;

    bool matches(const JointBoundary& now, std::uint64_t stream, const ProtectedRoute& exit,
                 std::uint32_t confirmed) const {
        return owner == now && epoch == stream && key == exit.key &&
            exit.version == owner.version && confirmed == revision;
    }
};

struct JointPassage {
    routing::Route side;
    std::size_t approach;
    static constexpr std::size_t exit_edges = 2; // вход и боковой выезд
};

// Дальний уже выиграл очередь. Ищем вариант, при котором ближний
// успеет уйти в сторону, пока дальний подъезжает к общей развилке.
inline std::optional<JointPassage> joint_passage(
    const Graph& g, routing::Router& router, const GrantWindow& window,
    std::span<const TrafficOccupant> occupants, std::span<const ProtectedRoute> held,
    const TrafficPassages& claims, const ProtectedRoute& far, const routing::Route& route,
    std::size_t grant, const ProtectedRoute& near, std::span<const std::string> planned) {
    if (near.nodes.size() != 1 || far.nodes.empty() || far.reached != far.edges.size() ||
        far.map != g.map_id || near.map != g.map_id || far.version != g.version || near.version != g.version ||
        grant > route.edges.size() || route.nodes.size() != route.edges.size() + 1 ||
        route.nodes.front() != far.nodes.back() || planned.size() < 2) return {};

    std::vector<std::uint32_t> direct;
    auto goal = near.nodes.front();
    for (const auto& id : planned) {
        const auto edge = g.edge_index.find(id);
        if (edge == g.edge_index.end() || g.edges[edge->second].from != goal) return {};
        direct.push_back(edge->second);
        goal = g.edges[edge->second].to;
    }
    const auto start = near.nodes.front();
    const auto x = g.edges[direct.front()].to;
    const auto path = std::span(route.nodes).first(grant + 1);
    const auto at = static_cast<std::size_t>(std::ranges::find(path, x) - path.begin());
    if (at < 2 || at >= grant || !window.is_junction(x) || g.edges[direct[1]].to != path[at - 1]) return {};

    // Исключаем только заменяемый horizon. Третий претендент или уже
    // выданная base оставляют в силе обычную очередь.
    const auto clear = [&](auto node) {
        return claims.can_wait(g.map_id, g.nodes[node].id, far.robot, near.robot);
    };
    if (!std::ranges::all_of(path.subspan(1, at), clear)) return {};
    const auto stop = window.junction_end(std::span(far.nodes).last(1), path, at - 1, false,
        [&](auto i) { return clear(path[i]); });
    if (!stop || !*stop) return {};

    // Один ограниченный поиск до прежней цели без возврата на общий путь.
    const auto arrival = window.remaining_time(std::span(route.edges).first(at), {0, 1.0});
    auto side = router.route(x, std::span(&goal, 1), [&](auto edge, auto to) {
        if (to == start || std::ranges::contains(path, to)) return false;
        if (g.edges[edge].from != x) return true;
        const std::array edges{direct.front(), edge};
        return to != goal && !window.is_junction(to) &&
            claims.can_wait(g.map_id, g.nodes[to].id, near.robot) &&
            window.clears_before_arrival(edges, arrival);
    }, 4'000);
    if (!side || side->edges.size() < 2) return {};
    side->nodes.insert(side->nodes.begin(), start);
    side->edges.insert(side->edges.begin(), direct.front());
    side->seconds = router.path_seconds(side->edges);
    constexpr auto count = JointPassage::exit_edges;
    const auto travel = window.remaining_time(std::span(side->edges).first(count), {0, 1.0});
    const auto extra = (side->seconds - router.path_seconds(direct)) * 1'000;
    if (!std::isfinite(extra) || extra >= std::min(arrival - travel, DetourTiming::max_exit_wait)) return {};

    // Проверяем две короткие base вместе. Копия не выдаёт разрешений.
    const auto main = std::ranges::find(held, far.robot, &ProtectedRoute::robot);
    if (main == held.end() || main->key != far.key || main->nodes != far.nodes ||
        main->edges != far.edges || main->reached != far.reached) return {};
    const FixedRouteGate gate;
    auto exit = near;
    exit.nodes.assign(side->nodes.begin(), side->nodes.begin() + count + 1);
    exit.edges.assign(side->edges.begin(), side->edges.begin() + count);
    const auto peer = std::ranges::find(held, near.robot, &ProtectedRoute::robot);
    if (peer == held.end() || peer->key != near.key || peer->nodes != near.nodes) return {};
    if (!gate.check(g, occupants, held, exit).granted) return {};
    std::vector<ProtectedRoute> trial(held.begin(), held.end());
    trial[peer - held.begin()] = std::move(exit);
    if (!gate.detour_approach_clear(g, occupants, trial, far, route, *stop, clear)) return {};
    return JointPassage{std::move(*side), *stop};
}

} // namespace traffic
