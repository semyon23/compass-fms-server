#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GroupPassage.hpp"
#include <cmath>

namespace traffic {

struct MergeRequest {
    const ProtectedRoute& path;  // Весь текущий шаг, включая horizon.
    std::size_t stop;            // Конец предлагаемой base в этом шаге.
    const JunctionBid& bid;
};

// Оценка по карте в секундах. Этот путь никому не выдаём.
inline std::optional<double> merge_loss(routing::Router& router, MergeRequest r) {
    const auto& p = r.path;
    if (p.nodes.size() != p.edges.size() + 1 || p.reached >= r.stop || r.stop >= p.edges.size())
        return {};
    const auto via = router.path_seconds(std::span(p.edges).subspan(p.reached));
    const auto bypass = router.route(p.nodes[p.reached], std::span(p.nodes).last(1),
        [&](auto, auto to) { return to != p.nodes[r.stop]; }, 4'000);
    // Поиск мог исчерпать лимит. Отсутствие результата не даёт приоритета.
    if (!bypass || !std::isfinite(via) || !std::isfinite(bypass->seconds)) return {};
    return std::max(0., bypass->seconds - via);
}

// first уже выиграл по времени. Меняем только порядок двух готовых заявок.
inline bool prefer_merge(routing::Router& router, MergeRequest first, MergeRequest other) {
    const auto& a = first.path;
    const auto& b = other.path;
    const auto eligible = [](MergeRequest r) {
        const auto& p = r.path;
        return r.bid.can_go_first && r.bid.stop_at >= 0 && r.bid.stop_at < kForever &&
            p.nodes.size() == p.edges.size() + 1 && r.stop < p.edges.size() &&
            r.stop > p.reached && r.stop - p.reached >= 2 &&
            p.nodes[r.stop + 1] != p.nodes[r.stop - 1];
    };
    if (!eligible(first) || !eligible(other) || a.map != b.map || a.version != b.version ||
        a.robot == b.robot || first.bid.rank.score != other.bid.rank.score ||
        other.bid.rank < first.bid.rank || std::abs(first.bid.stop_at - other.bid.stop_at) > passage_tie)
        return false;

    // Разные подъезды, общее ребро до остановки и одно направление за ней.
    const auto i = first.stop, j = other.stop;
    if (a.nodes[i - 2] == b.nodes[j - 2] || a.edges[i - 1] != b.edges[j - 1] ||
        a.edges[i] != b.edges[j] || a.nodes.back() == b.nodes.back()) return false;

    // Выигрыш должен покрывать всю выдачу второго робота с запасом.
    const auto cost = merge_loss(router, other);
    const double budget = (double(other.bid.stop_at) + passage_margin) / 1000.;
    if (!cost || *cost <= budget) return false;
    const auto first_loss = merge_loss(router, first);
    return first_loss && *cost - *first_loss > budget;
}

} // namespace traffic
