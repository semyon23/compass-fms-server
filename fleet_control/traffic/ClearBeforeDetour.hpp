#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GroupPassage.hpp"
#include <cmath>

namespace traffic {

// Если продление ведёт по исходному пути и занимает часть объезда за
// развилкой, прежнее сравнение с полностью свободным объездом устарело.
inline bool recheck_after_extension(const routing::Router& router, const ProtectedRoute& direct,
    std::size_t blocked, const routing::Route& via, std::size_t grant, const ProtectedRoute& exit) {
    if (direct.map != exit.map || direct.version != exit.version || direct.robot == exit.robot ||
        direct.nodes.size() != direct.edges.size() + 1 || exit.nodes.size() != exit.edges.size() + 1 ||
        via.nodes.size() != via.edges.size() + 1 || !grant || grant >= via.edges.size() ||
        blocked <= direct.reached || blocked >= direct.edges.size() || exit.reached >= exit.edges.size() ||
        direct.nodes[direct.reached] != via.nodes.front() || direct.nodes.back() != via.nodes.back() ||
        direct.nodes[blocked] != exit.nodes[exit.reached]) return false;

    // Только реальные рёбра выдачи. Встречный выезд и один horizon не подходят.
    const auto ahead = std::span(exit.edges).subspan(exit.reached);
    const auto path = std::span(direct.edges).subspan(direct.reached);
    if (ahead.size() > direct.edges.size() - blocked ||
        !std::equal(ahead.begin(), ahead.end(), direct.edges.begin() + blocked)) return false;
    // Подъезд по общей части ещё оставляет выбор. Его задерживать незачем.
    if (grant <= path.size() && std::equal(via.edges.begin(), via.edges.begin() + grant, path.begin()))
        return false;
    const auto added = std::span(exit.nodes).subspan(exit.reached + 1);
    const auto tail = std::span(via.nodes).subspan(grant + 1);
    if (std::ranges::find_first_of(added, tail) == added.end()) return false;

    // Сравниваем от одной границы до одной цели. Время влияет только на порядок.
    const auto saved = router.path_seconds(via.edges) - router.path_seconds(path);
    const auto leave = router.path_seconds(ahead.first(1));
    return std::isfinite(saved) && saved > leave + DetourTiming::limits.release_margin / 1'000.0;
}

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

// При назначении свободным был только объезд. Проверяем, поможет ли
// выезд второго робота вернуть короткий путь до первого разрешения.
inline bool prefer_start_after_exit(const Graph& graph, routing::Router& router,
    const GrantWindow& window, std::span<const TrafficOccupant> fleet,
    std::span<const ProtectedRoute> held, const ProtectedRoute& assigned,
    const ProtectedRoute& exit, GrantRank start_rank, GrantRank exit_rank) {
    if (assigned.reached || assigned.nodes.size() != assigned.edges.size() + 1 ||
        assigned.edges.empty() || exit.nodes.size() != exit.edges.size() + 1 ||
        exit.reached >= exit.edges.size() || assigned.map != graph.map_id ||
        exit.map != graph.map_id || assigned.version != graph.version || exit.version != graph.version ||
        start_rank.score != exit_rank.score || exit_rank.wait_ms <= start_rank.wait_ms) return false;

    // У обоих вариантов один въезд. После выдачи лидеру его резерв сам
    // закроет въезд до State. Не ставим таймер и не удерживаем другой путь.
    const auto leaving = std::span(exit.nodes).subspan(exit.reached);
    if (assigned.nodes[1] != leaving[1] || !window.is_junction(leaving[1])) return false;
    const auto start = std::ranges::find(held, assigned.robot, &ProtectedRoute::robot);
    if (start == held.end() || start->key != assigned.key || start->nodes.size() != 1 ||
        start->nodes.front() != assigned.nodes.front()) return false;
    constexpr std::size_t max_expansions = 4'000;
    auto short_path = router.route(assigned.nodes.front(), std::span(assigned.nodes).last(1), {}, max_expansions);
    if (!short_path || short_path->nodes.size() < 3 || short_path->nodes[1] != leaving[1] ||
        !std::ranges::contains(std::span(short_path->nodes).subspan(2), leaving.front())) return false;

    // Считаем до освобождения последнего конфликта с учётом габаритов.
    // Выигрыш должен покрыть всю паузу с запасом даже для уступающего.
    const StoppedPassage leader{.nodes = leaving, .rank = exit_rank, .ready = true,
        .edges = std::span(exit.edges).subspan(exit.reached), .robot = exit.robot};
    const auto delay = departure_release(window, {graph, fleet}, leader, assigned.robot, short_path->nodes);
    const auto saving = (router.path_seconds(assigned.edges) - short_path->seconds) * 1'000;
    if (!delay || delay > DetourTiming::max_exit_wait || !std::isfinite(saving) || saving <= delay) return false;

    // Только прогноз на копии. Третий робот и его base остаются на карте.
    auto direct = *start;
    direct.nodes = std::move(short_path->nodes);
    direct.edges = std::move(short_path->edges);
    return clear_after_exit(graph, fleet, held, direct, exit);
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
