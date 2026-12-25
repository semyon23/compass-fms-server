#pragma once

#include "missions/FollowingQueue.hpp"
#include <chrono>

namespace traffic {

// Один экземпляр на план миссии. Сохраняет срок пересмотра, без права на проезд.
class FollowingReview {
public:
    using Tick = std::chrono::steady_clock::time_point;
    enum class Action { Detour, Wait, Approach, Sync };
    struct Input {
        const Graph& graph;
        const GrantWindow& window;
        const ProtectedRoute& wanted; // Робот подтвердил остановку в wanted.reached.
        const routing::Route& detour;
        std::span<const FollowingQueue::Link> chain;
        Tick now;
        std::optional<Tick> deadline;
        bool safe_here;
        bool safe_approach;
        std::size_t released_edges{}; // Проверенная свободная часть исходного пути.
        bool detour_available = true; // Есть разрешимая граница на объезде.
    };
    struct Choice {
        Action action = Action::Detour;
        Time direct_ms{}, detour_ms{};
        Tick until{};
        std::string peer;
        std::size_t edges{};
    };

    [[nodiscard]] Choice choose(const Input& input);
    // Даже общий префикс проверяем по актуальным резервам и габаритам.
    [[nodiscard]] static GateResult approach(const Graph& graph, std::span<const TrafficOccupant> fleet,
        std::span<const ProtectedRoute> held, const ProtectedRoute& path, std::size_t count = 1);
    [[nodiscard]] bool expired(const ProtectedRoute& path, Tick now) const;
    [[nodiscard]] std::optional<Tick> deadline(const ProtectedRoute& path) const;
    // Срок предложения. Его сохранит PassageOrder, только если группа согласится.
    [[nodiscard]] std::optional<Tick> group_deadline(const Input&, const ProtectedRoute& leader) const;

private:
    // Держим только срок и идентификаторы. Разрешение проезда сюда не попадает.
    struct Limit {
        std::string key;
        std::uint32_t version;
        std::size_t boundary;
        Tick until;
        std::optional<Tick> sync_until;
        std::string leader;
        std::string waiting_node;
        std::uint32_t revision{};
        std::string moving_node;
    };
    std::optional<Limit> limit_;
    bool handover(const Input& in) const;
    bool same_boundary(const ProtectedRoute& route) const;
};

} // namespace traffic
