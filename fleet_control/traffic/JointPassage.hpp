#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/PointPassage.hpp"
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

// Намерение на один проход планировщика. Не попадает в base и журнал команд.
class JointCycle {
    struct Approach {
        std::string map, robot;
        std::uint32_t version;
        std::vector<std::uint32_t> nodes;
    };
    std::vector<Approach> approaches_;

public:
    bool empty() const { return approaches_.empty(); }
    void clear() { approaches_.clear(); }

    // Копируем только проверенный подъезд. Остальной horizon остаётся свободным.
    void hold(const ProtectedRoute& base, std::span<const std::uint32_t> path) {
        approaches_.push_back({base.map, base.robot, base.version, {path.begin(), path.end()}});
    }

    const std::string* blocker(const DepartureGeometry& geometry, std::string_view robot,
                               std::span<const std::uint32_t> path) const {
        for (const auto& a : approaches_) {
            if (a.map != geometry.graph.map_id || a.version != geometry.graph.version || a.robot == robot)
                continue;
            // Ноль означает независимые пути с учётом габаритов обоих роботов.
            if (geometry.clear_after(a.robot, a.nodes, robot, path) != 0) return &a.robot;
        }
        return nullptr;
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

// В группе может быть несколько маршрутов. На выбранном участке
// допускаем только один встречный путь. Остальные заявки сохраняем.
inline std::optional<std::size_t> joint_opponent(
    std::span<const StoppedPassage> group, const PassageExit& far) {
    if (far.member >= group.size() || far.shared.none()) return {};
    const auto& leader = group[far.member];
    if (!leader.ready || far.edges >= leader.nodes.size() || far.edges > far.shared.size()) return {};
    const auto lane = leader.nodes.first(far.edges + 1);
    std::optional<std::size_t> peer;
    for (std::size_t i = 0; i < group.size(); ++i) {
        if (i == far.member) continue;
        const auto& other = group[i];
        if (other.rank.score > leader.rank.score &&
            std::ranges::find_first_of(other.nodes, lane) != other.nodes.end()) return {};
        const auto reverse = opposing_edges_for(lane, other.nodes);
        if (reverse.none()) continue;
        if (peer || other.rank.score != leader.rank.score) return {};
        // Участок за границей выдачи пока не участвует в выборе.
        for (std::size_t e = 0; e < far.edges; ++e)
            if (reverse[e] != far.shared[e]) return {};
        peer = i;
    }
    return peer;
}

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
    if (near.robot == far.robot || near.nodes.size() != 1 || !near.edges.empty() || near.reached ||
        far.nodes.size() != far.edges.size() + 1 || far.reached != far.edges.size() ||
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

    // На въезде и в точке ожидания исключаем только заменяемый horizon.
    // Поперечную заявку можно пересечь, но останавливаться на ней нельзя.
    const auto clear = [&](auto node) {
        return claims.can_wait(g.map_id, g.nodes[node].id, far.robot, near.robot);
    };
    if (!clear(x)) return {};
    bool crossing = false;
    for (auto v : path.subspan(1, at - 1)) {
        if (clear(v)) continue;
        if (!window.is_junction(v) || !claims.transit_only(g.map_id, g.nodes[v].id)) return {};
        crossing = true;
    }
    const auto stop = window.junction_end(std::span(far.nodes).last(1), path, at - 1, false,
        [&](auto i) { return clear(path[i]); });
    if (!stop || !*stop || *stop >= at) return {};

    // В будущем разрешаем пересечь полосу через отдельный перекрёсток.
    // Обе короткие base, въезд и выход дальнего остаются раздельными.
    const auto interior = path.subspan(*stop + 1, at - *stop - 1);
    const auto arrival = window.remaining_time(std::span(route.edges).first(at), {0, 1.0});
    auto side = router.route(x, std::span(&goal, 1), [&](auto edge, auto to) {
        if (to == start) return false;
        if (std::ranges::contains(path, to))
            return crossing && to != goal && window.is_junction(to) && std::ranges::contains(interior, to) &&
                   !std::ranges::contains(path, g.edges[edge].from);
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
    // Для изолированной пары сохраняем прежний предел. При поперечном
    // движении считаем остаток после обоих подъездов с запасом на проезд.
    auto budget = std::min(arrival - travel, DetourTiming::max_exit_wait);
    if (crossing) {
        const auto approach = window.remaining_time(std::span(route.edges).first(*stop), {0, 1.0});
        budget = arrival - std::max(travel, approach) - passage_margin;
    }
    if (budget <= 0 || !std::isfinite(extra) || extra >= budget) return {};

    // Проверяем две короткие base вместе. Копия не выдаёт разрешений.
    const auto main = std::ranges::find(held, far.robot, &ProtectedRoute::robot);
    if (main == held.end() || *main != far) return {};
    const FixedRouteGate gate;
    auto exit = near;
    exit.nodes.assign(side->nodes.begin(), side->nodes.begin() + count + 1);
    exit.edges.assign(side->edges.begin(), side->edges.begin() + count);
    const auto peer = std::ranges::find(held, near.robot, &ProtectedRoute::robot);
    if (peer == held.end() || *peer != near) return {};
    if (!gate.check(g, occupants, held, exit).granted) return {};
    std::vector<ProtectedRoute> trial(held.begin(), held.end());
    trial[peer - held.begin()] = std::move(exit);
    if (!gate.detour_approach_clear(g, occupants, trial, far, route, *stop, clear)) return {};
    return JointPassage{std::move(*side), *stop};
}

} // namespace traffic
