#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GrantWait.hpp"

namespace traffic {

struct ReadyPassage {
    ProtectedRoute path;
    GrantRank rank;
};

// Это порядок ожидания. Разрешение на движение выдаёт только обычный шлюз.
struct GroupTurn {
    using Clock = std::chrono::steady_clock;
    static constexpr Time max_wait = 30'000;
    ProtectedRoute route;
    // route принадлежит ожидающему. Для встречного храним только путь до выхода.
    // Это намерение, резерв появится при успешной постановке ExtendMission.
    std::optional<ProtectedRoute> peer;
    const ProtectedRoute& first() const { return peer ? *peer : route; }
    bool terminal_exit = false;
    bool closing_leader = false;  // Ещё ждём общую готовность после закрытия лидера.
    GrantWindow::PassageEdges shared;
    std::string leader, key;
    std::size_t leave{};
    std::uint32_t exit_node{}, revision{};
    Clock::time_point until;
    std::vector<std::string> yielding;
    enum class Next { Replan, Hold, Grant };
    Next review(const Graph&, std::span<const TrafficOccupant>, std::span<const ProtectedRoute>,
                const DetourObservation&, Clock::time_point) const;
    using Submit = std::function<bool(const ProtectedRoute&, const GrantWindow::PassageEdges&)>;
    Next advance(const Graph&, std::span<const TrafficOccupant>, std::span<const ProtectedRoute>,
                 const DetourObservation&, Clock::time_point, const Submit&);
    bool active = true;
    std::vector<std::string> participants;
    std::uint64_t epoch{};
    struct Cost {
        Time finish{}, wait{};
        void add(Time drive, Time delay);
        bool beats(Cost other) const;
    } detour, direct, peers_first;
};

std::optional<GroupTurn> group_detour(
    const GrantWindow& window, const ReadyPassage& self, const routing::Route& via,
    std::size_t grant, const ProtectedRoute& leader, const DetourObservation& motion,
    std::span<const ReadyPassage> peers, GroupTurn::Clock::time_point now,
    const FixedRouteGate::CanWait& safe);

} // namespace traffic
