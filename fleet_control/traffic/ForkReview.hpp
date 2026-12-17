#pragma once

#include "traffic/FixedRouteGate.hpp"
#include <algorithm>
#include <chrono>
#include <span>

namespace traffic {

// На этой границе base можно отложить поворот лишь один раз.
// Решение не даёт разрешения ехать и не удерживает чужой маршрут.
struct ForkReview {
    using Clock = std::chrono::steady_clock;
    std::string route, owner, leader;
    std::size_t reached;
    Clock::time_point until;

    struct Growth {
        const ProtectedRoute* route;
        std::size_t first; // Первый узел, добавленный после расчёта кандидата.
        std::uint32_t revision; // Подтверждённая ревизия до продления.
    };
    struct Peer {
        bool stopped = false;
        const DetourWait* wait = nullptr;
    };
};

// P → X → B и P → X → D. Робот в B ждёт выезда лидера, а только что
// выданная лидеру base закрыла объезд за D. Решаем до выдачи X → D.
inline const ProtectedRoute* wait_at_fork(
    const GrantWindow& window, const ProtectedRoute& base, const ProtectedRoute& wanted,
    const routing::Route& via, std::size_t grant, std::span<const ProtectedRoute> held,
    std::span<const ForkReview::Growth> added, ForkReview::Clock::time_point now,
    std::uint64_t waited_ms, std::optional<ForkReview>& review,
    const std::function<ForkReview::Peer(const ProtectedRoute&)>& observe,
    const FixedRouteGate::CanWait& safe_here) {
    using namespace std::chrono;
    const bool same = review && review->route == base.key && review->reached == base.reached;
    const auto old = base.nodes.size();
    if ((same ? now >= review->until : added.empty()) || !old || base.reached != old - 1 ||
        grant < 2 || grant > via.edges.size() || via.nodes.size() != via.edges.size() + 1 ||
        wanted.key != base.key || wanted.map != base.map || wanted.version != base.version ||
        wanted.nodes.size() <= old + 1 || wanted.nodes.size() != wanted.edges.size() + 1 ||
        base.nodes.back() != via.nodes[0] || wanted.nodes[old - 1] != via.nodes[0] ||
        via.nodes.back() != wanted.nodes.back() || via.edges[0] != wanted.edges[old - 1] ||
        via.nodes[1] != wanted.nodes[old] || via.nodes[2] == wanted.nodes[old + 1] ||
        window.is_junction(via.nodes[0]) || !window.is_junction(via.nodes[1])) return nullptr;

    const auto peer = std::ranges::find_if(held, [&](const auto& r) {
        return r.robot != base.robot && r.map == base.map && r.version == base.version &&
            r.reached < r.nodes.size() && r.nodes[r.reached] == wanted.nodes[old + 1];
    });
    if (peer == held.end() || (same && review->owner != peer->key)) return nullptr;
    const auto [stopped, wait] = observe(*peer);
    if (!stopped) return nullptr;

    // Сравниваем от одного узла. Уже потраченное ожидание засчитываем и
    // при смене объезда. Даже при очень дорогом пути не ждём дольше лимита.
    const auto direct = window.remaining_time(std::span(wanted.edges).subspan(old - 1), {0, 1.0});
    const auto around = window.remaining_time(via.edges, {0, 1.0});
    if (around == kForever || around <= direct) return nullptr;
    const auto limit = std::min(DetourTiming::max_exit_wait, around - direct - DetourTiming::limits.release_margin);
    if (limit <= 0 || waited_ms >= static_cast<std::uint64_t>(limit)) return nullptr;
    auto until = now + milliseconds(limit - static_cast<Time>(waited_ms));

    if (peer->reached + 1 < peer->nodes.size()) {
        // Сосед получил выезд. Дадим прийти State, не начиная новое ожидание.
        if (!same) return nullptr;
        until = std::min(until, now + milliseconds(DetourTiming::max_state_review));
    } else {
        if (!wait || !wait->confirmed_exit || !wait->blocker_order || wait->until <= now ||
            wait->route_key != peer->key || wait->blocker_order->map_version != base.version ||
            (same && review->leader != wait->blocker_key)) return nullptr;
        until = std::min(until, wait->until);
        if (!same) {
            // Старый резерв, horizon и общая часть после слияния не считаются.
            const auto end = std::min(via.edges.size(), GrantWindow::intersection_lookahead);
            const auto direct_tail = std::span(wanted.nodes).subspan(old);
            const auto closes_branch = [&](const ForkReview::Growth& change) {
                if (!change.route || change.revision != wait->blocker_order->revision) return false;
                const auto& r = *change.route;
                if (r.key != wait->blocker_key || r.robot != wait->blocker || r.robot == base.robot ||
                    r.map != base.map || r.version != base.version || r.reached != wait->blocker_reached ||
                    change.first >= r.nodes.size()) return false;
                const auto fresh = std::span(r.nodes).subspan(change.first);
                for (auto i = grant + 1; i <= end; ++i) {
                    if (std::ranges::contains(direct_tail, via.nodes[i])) break;
                    if (std::ranges::contains(fresh, via.nodes[i])) return true;
                }
                return false;
            };
            if (std::ranges::none_of(added, closes_branch)) return nullptr;
        }
    }
    if (!safe_here(base.nodes.back())) return nullptr;
    if (same) review->until = std::min(review->until, until);
    else review = ForkReview{base.key, peer->key, wait->blocker_key, base.reached, until};
    return &*peer;
}

} // namespace traffic
