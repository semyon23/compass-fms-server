#include "traffic/JointPassage.hpp"

#include <array>
#include <cmath>

namespace traffic {
namespace {
std::vector<std::uint32_t> planned_edges(const Graph& g, std::uint32_t from,
                                         std::span<const std::string> planned) {
    std::vector<std::uint32_t> direct;
    direct.reserve(planned.size());
    for (const auto& id : planned) {
        const auto edge = g.edge_index.find(id);
        if (edge == g.edge_index.end() || edge->second >= g.edges.size() || g.edges[edge->second].from != from) return {};
        direct.push_back(edge->second);
        from = g.edges[edge->second].to;
    }
    return direct;
}

// Оценка времени служит только для выбора варианта. Она не освобождает участок.
bool fits_exit_window(const GrantWindow& window, Time arrival, bool crossing,
                      std::span<const std::uint32_t> approach_edges,
                      const routing::Route& side, double original_seconds) {
    const auto travel = window.remaining_time(std::span(side.edges).first(JointPassage::exit_edges), {0, 1.0});
    const auto extra = (side.seconds - original_seconds) * 1'000;
    // Для изолированной пары сохраняем прежний предел. При поперечном
    // движении считаем остаток после обоих подъездов с запасом на проезд.
    auto budget = std::min(arrival - travel, DetourTiming::max_exit_wait);
    if (crossing) {
        const auto approach = window.remaining_time(approach_edges, {0, 1.0});
        budget = arrival - std::max(travel, approach) - passage_margin;
    }
    return budget > 0 && std::isfinite(extra) && extra < budget;
}

ProtectedRoute prefix(ProtectedRoute base, const routing::Route& route, std::size_t edges) {
    base.nodes.insert(base.nodes.end(), route.nodes.begin() + 1, route.nodes.begin() + edges + 1);
    base.edges.insert(base.edges.end(), route.edges.begin(), route.edges.begin() + edges);
    return base;
}
} // namespace

// Дальний уже выиграл очередь. Ищем вариант, при котором ближний
// успеет уйти в сторону, пока дальний подъезжает к общей развилке.
std::optional<JointPassage> joint_passage(
    const Graph& g, routing::Router& router, const GrantWindow& window,
    const TrafficPassages& claims, const ProtectedRoute& far, const routing::Route& route,
    std::size_t grant, const ProtectedRoute& near, std::span<const std::string> planned,
    const JointAdmission& admit) {
    if (!admit || far.nodes.empty() || near.robot == far.robot || near.nodes.size() != 1 ||
        !near.edges.empty() || near.reached ||
        far.nodes.size() != far.edges.size() + 1 || far.reached != far.edges.size() ||
        far.map != g.map_id || near.map != g.map_id || far.version != g.version || near.version != g.version ||
        grant > route.edges.size() || route.nodes.size() != route.edges.size() + 1 ||
        route.nodes.front() != far.nodes.back()) return {};

    const auto direct = planned_edges(g, near.nodes.front(), planned);
    if (direct.size() < 2) return {};
    const auto goal = g.edges[direct.back()].to;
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
    if (!stop || !*stop || *stop >= at || !clear(path[*stop])) return {};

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
    if (!fits_exit_window(window, arrival, crossing, std::span(route.edges).first(*stop),
                          *side, router.path_seconds(direct))) return {};

    // Сначала проверяем самостоятельный выезд. Если вторая команда не состоится,
    // первая base останется в силе. Затем проверяем два участка на исходном снимке.
    const std::array pair{prefix(near, *side, count), prefix(far, route, *stop)};
    if (!admit(std::span(pair).first(1)) || !admit(pair)) return {};
    return JointPassage{std::move(*side), *stop};
}

} // namespace traffic
