#pragma once

#include "missions/following/FollowingQueue.hpp"

namespace traffic {
struct ReadyPassage;

// Запрос на повторное сравнение путей. Здесь нет права въезда и нет своего таймера.
struct RouteRequest {
    const Graph& graph;
    std::span<const TrafficOccupant> fleet;
    std::span<const ProtectedRoute> held;
    const ProtectedRoute& path;
    const routing::Route& via;

    // Номер въезда отличает два прохода через тот же узел на кольцевом маршруте.
    struct Passage {
        std::string robot, map;
        std::size_t entry;
        std::uint32_t in_edge, out_edge;
        bool operator==(const Passage&) const = default;
    };
    enum class Reason { None, Release, Crossing, CrossingSync, BoundarySync };
    struct Check {
        Reason reason = Reason::None;
        Time clearance_ms{}; // Оценка для сравнения. Она не снимает резерв.
        bool clear_after_exit{}; // Для первого ожидания должен быть проверен весь путь.
        std::optional<Passage> passage;
        std::size_t released{};
    };
    [[nodiscard]] Check before_turn(const FollowingQueue::Link& link, const DetourTiming& timing,
                                    std::span<const ReadyPassage> opposing) const;
};

} // namespace traffic
