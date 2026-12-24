#pragma once

#include "traffic/ForkReview.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RouteEvaluation.hpp"

#include <span>
#include <string_view>

namespace traffic::grant_queue {

// Даже при Current предложение ещё должно пройти допуск к выдаче base.
enum class Check { Current, Route, Approach, Replan };

struct Review {
    bool order_sensitive; // Выбор очередности зависел от прежних резервов.
    bool linked_first;
    bool linked_approach;
    bool dependent;       // Лидер уже получил проезд до сравнения заявок.

    [[nodiscard]] Check select(bool changed, const LinkedTurns& linked,
                               std::span<const ForkReview::Growth> since_link,
                               const ProtectedRoute& proposed) const;
};

// Выезд проверяем вместе с подъездом. В выдаваемую base он не входит.
bool exit_clear(const Graph& graph, const ProtectedRoute& route, std::uint32_t edge,
                const auto& clear, const auto& can_stop) {
    auto trial = route;
    trial.edges.push_back(edge);
    trial.nodes.push_back(graph.edges[edge].to);
    return clear(trial) && can_stop(trial.nodes.back());
}

struct Follower {
    std::string_view map;
    IntersectionApproach approach;
    GrantRank rank;
};

// Меняем местами только одну пару. Третий претендент сохраняет общий порядок.
// Получаем вид пути до перестановки. Ссылки на перемещённые пути не сохраняем.
std::size_t first_follower(const GrantWindow& window, std::size_t count, const auto& bid_at) {
    if (count < 2) return 0;
    const auto head = bid_at(0);
    std::optional<std::size_t> first;
    for (std::size_t j = 1; j < count; ++j) {
        const auto peer = bid_at(j);
        if (head.map != peer.map) continue;
        const auto order = first_following_approach(window, {head.approach, peer.approach},
                                                    {head.rank, peer.rank});
        if (!order) continue;
        if (first) return 0;
        first = *order == 1 ? j : 0;
    }
    return first.value_or(0);
}

// В обеих очередях считаем только установленные резервы, включая ранние выдачи.
// Оставшиеся заявки будем заново проверять по следующему снимку.
void serve(std::span<const std::size_t> order, std::size_t followers, const auto& full,
           const auto& try_ranked, const auto& try_following) {
    for (const auto i : order) {
        if (full()) return;
        try_ranked(i);
    }
    for (std::size_t i = 0; i < followers; ++i) {
        if (full()) return;
        try_following(i);
    }
}

} // namespace traffic::grant_queue
