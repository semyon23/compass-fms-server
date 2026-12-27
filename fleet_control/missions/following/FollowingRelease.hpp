#pragma once

#include "missions/following/FollowingQueue.hpp"
#include "traffic/RouteContinuation.hpp"

namespace traffic {

// На одном снимке проверяем только путь за ближайшим роботом.
// Разрешение проезда по-прежнему устанавливает BaseManager.
struct FollowingRelease {
    const Graph& graph;
    const GrantWindow& window;
    std::span<const TrafficOccupant> fleet;
    std::span<const ProtectedRoute> held;
    const ProtectedRoute& path;
    const FollowingQueue::Link& leader;

    using Test = std::function<bool(std::size_t)>; // Абсолютный индекс в path.
    [[nodiscard]] GateResult propose(const Test& stop, const Test& opposing) const;

    // Можно отложить только тот же объезд при расхождении двух сообщений.
    [[nodiscard]] static bool can_sync(const RouteContinuation& selected,
        const routing::Route& via, const FollowingQueue::Link& leader);
};
} // namespace traffic
