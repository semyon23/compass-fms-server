#pragma once

#include "traffic/GroupDetour.hpp"

namespace traffic {

// Прогноз на один проход. Не меняет сохранённую очередь и не выдаёт base.
struct QueueRecheck {
    const Graph& graph;
    const GrantWindow& window;
    std::span<const TrafficOccupant> fleet;
    std::span<const ProtectedRoute> held;

    using CanStop = std::function<bool(const ProtectedRoute&, std::size_t)>;
    static bool shares_lane(const ProtectedRoute& leader, const ProtectedRoute& path);
    [[nodiscard]] std::optional<DepartureOrder> predict(const ProtectedRoute& leader,
        std::uint32_t revision, std::uint64_t epoch, std::span<const ReadyPassage> stopped,
        const CanStop& can_stop) const;
};
} // namespace traffic
