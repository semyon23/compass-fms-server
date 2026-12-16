#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/TrafficPassages.hpp"

#include <algorithm>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <vector>

namespace traffic {

struct MergePeers { std::size_t lead, opposing; };

// Смотрим только на претендентов на выбранный отрезок. Вторая встречная
// заявка или ещё один въезд требуют обычной групповой очереди.
inline std::optional<MergePeers> merge_peers(std::span<const StoppedPassage> group, const PassageExit& far) {
    if (far.member >= group.size() || far.shared.none()) return {};
    const auto& winner = group[far.member];
    if (!winner.ready || far.edges >= winner.nodes.size()) return {};
    const auto lane = winner.nodes.first(far.edges + 1);
    std::optional<std::size_t> lead, opposing;
    for (std::size_t i = 0; i < group.size(); ++i) {
        if (i == far.member) continue;
        const auto& peer = group[i];
        const auto first = std::ranges::find_first_of(peer.nodes, lane);
        if (first == peer.nodes.end()) continue;
        const auto gap = static_cast<std::size_t>(first - peer.nodes.begin());
        if (gap == 1 && peer.ready && peer.rank.score == winner.rank.score && !lead) lead = i;
        else if (gap > opposing_entry_edges && peer.rank.score <= winner.rank.score && !opposing) opposing = i;
        else return {};
    }
    if (!lead || !opposing) return {};
    return MergePeers{*lead, *opposing};
}

// Короткий подъезд разрешён только против одного невыданного хвоста.
// Запоминаем путь встречного от входа до места ожидания, без ссылок на снимок.
struct MergeGuard {
    std::string mission, robot, key;
    std::vector<std::string> lane;

    bool permits(const TrafficPassages& claims, const ProtectedRoute& approach,
                 const ProtectedRoute& opposing, std::span<const std::string> tail,
                 std::string_view stop) const {
        if (lane.empty() || lane.back() != stop || opposing.robot != robot || opposing.key != key ||
            opposing.map != approach.map || opposing.version != approach.version ||
            !claims.can_wait(approach.map, stop, approach.robot, robot)) return false;
        // Отсчёт от КОНЦА выданной base. Вход уже близко, изменён путь или
        // точка стала целью встречного — прежний расчёт больше не годится.
        tail = tail.first(std::min(tail.size(), GrantWindow::intersection_lookahead + 1));
        const auto first = std::ranges::find_first_of(tail, lane);
        const auto gap = static_cast<std::size_t>(first - tail.begin());
        return gap > opposing_entry_edges && tail.size() - gap > lane.size() &&
            std::ranges::equal(tail.subspan(gap, lane.size()), lane);
    }
};

struct MergeApproach {
    std::size_t edges;
    MergeGuard guard;
};

// Оба выхода уже проверены на одном снимке. Ближний входит следующим
// ребром. Дальний выиграл группу, но ещё не получил разрешение на проезд.
inline std::optional<MergeApproach> merge_approach(
    const Graph& graph, const GrantWindow& window, const TrafficPassages& claims,
    std::span<const TrafficOccupant> occupants, const ProtectedRoute& base, std::string_view leader,
    const IntersectionApproach& far, const IntersectionApproach& near,
    const ProtectedRoute& opposing, const std::string& mission, std::span<const std::string> tail) {
    if (base.map != graph.map_id || base.version != graph.version || base.robot == leader ||
        opposing.robot == leader || opposing.robot == base.robot || near.nodes.size() < 4 || near.edges.size() + 1 != near.nodes.size() ||
        far.nodes.size() <= near.nodes.size() || far.edges.size() + 1 != far.nodes.size() ||
        far.edges.size() > GrantWindow::intersection_lookahead || !window.is_junction(near.nodes[1]) ||
        base.nodes.empty() || base.nodes.back() != far.nodes.front() || base.reached != base.edges.size() ||
        opposing.nodes.empty() || tail.empty() || graph.nodes.at(opposing.nodes.back()).id != tail.front())
        return {};

    // Разные подъезды, одна полоса в одном направлении, разные выходы.
    const auto at = far.nodes.size() - near.nodes.size() + 1;
    const auto common = near.nodes.subspan(1, near.nodes.size() - 2);
    if (!std::ranges::equal(far.nodes.subspan(at, common.size()), common) ||
        std::ranges::find_first_of(far.nodes.first(at), near.nodes) != far.nodes.begin() + at ||
        std::ranges::contains(far.nodes, near.nodes.back()) ||
        std::ranges::contains(near.nodes, far.nodes.back())) return {};
    if (far.to_boundary || near.to_boundary) return {};
    const auto arrival = window.remaining_time(far.edges.first(at), {0, 1.0});
    if (!window.clears_before_arrival(near.edges, arrival)) return {};

    // Проверяем всю встречную полосу в обратном порядке. До неё
    // встречный не должен выходить на подъезд с другого ответвления.
    tail = tail.first(std::min(tail.size(), GrantWindow::intersection_lookahead + 1));
    const auto id = [&](auto v) -> const auto& { return graph.nodes.at(v).id; };
    const auto entry = std::ranges::find_first_of(tail, far.nodes, {}, std::identity{}, id);
    const auto rest = tail.subspan(entry - tail.begin());
    if (rest.size() < common.size() ||
        !std::ranges::equal(rest.first(common.size()), common | std::views::reverse, {}, std::identity{}, id)) return {};

    // Оставляем дальнего вне перекрёстка. До общего узла выдавать нельзя.
    const auto end = window.junction_end(far.nodes.first(1), far.nodes, at - 1, false,
        [&](auto i) { return !window.is_junction(far.nodes[i]); });
    if (!end || !*end) return {};
    const auto& stop = graph.nodes.at(far.nodes[*end]).id;
    const auto last = std::ranges::find(rest, stop);
    if (last == rest.end()) return {};
    MergeGuard guard{mission, opposing.robot, opposing.key, {rest.begin(), last + 1}};
    if (!guard.permits(claims, base, opposing, tail, stop)) return {};
    // Даже после выезда корпус ближнего не должен закрыть продолжение.
    const PointPassage parked(graph, occupants, {}, ProjectedStop{leader, near.nodes.back()});
    if (parked.unknown_geometry() || std::ranges::any_of(far.edges.subspan(*end),
            [&](auto e) { return parked.edge_blocker(base.robot, e).has_value(); })) return {};
    return MergeApproach{*end, std::move(guard)};
}

} // namespace traffic
