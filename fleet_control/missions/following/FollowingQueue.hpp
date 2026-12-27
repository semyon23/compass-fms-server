#pragma once

#include "missions/TrafficChanges.hpp"
#include "traffic/FixedRouteGate.hpp"
#include <nlohmann/json_fwd.hpp>

class ExtensionCommand;

namespace traffic {

// Объяснение задержки на исходном пути. Не даёт права менять base или очередь.
struct FollowingQueue {
    enum class State { WaitingBase, Moving, Stopped, Paused, FieldStop, Fault,
                       Idle, Pending, OutOfSync, Unknown, Cycle };
    enum class Direction { Same, Other, Unknown };

    struct Peer {
        const fms::v1::RobotStatus* robot{};
        std::optional<TrafficChanges::Step> step;
        std::optional<ProtectedRoute> plan; // Только текущий шаг ожидающего робота.
        const ExtensionCommand* extension{}; // Действует только на время inspect().
    };
    struct Link {
        std::string robot, target;
        State state;
        Direction direction;
        std::string recheck_at; // Узел на base владельца. Освобождение проверяем заново.
        std::string occupied, progress; // Снимок парка и сообщение о ходе миссии.
        std::string key; // Заказ владельца резерва.
        std::size_t free_edges{};
        std::uint32_t revision{}; // Номер принятой роботом команды.
        bool has_exit{};
        bool adjacent_update{}; // Два сообщения одного заказа на соседних узлах.
        bool arriving{}; // Остановка у конца последнего ребра. Узел ещё не подтверждён.
        bool final_update{}; // Итоговый State получен, последнее ребро ещё в резерве.
        bool extending{}; // Сверяем продление. revision ещё относится к прежней base.
        bool boundary_update{}; // State и прогресс по разные стороны последнего ребра base.
    };

    const Graph& graph;
    std::span<const TrafficOccupant> fleet;
    std::span<const ProtectedRoute> held;
    std::string_view instance;
    std::int64_t now_ms;
    std::function<Peer(const TrafficOccupant&, const ProtectedRoute*)> read;

    [[nodiscard]] std::vector<Link> inspect(const ProtectedRoute& wanted) const;
};

void to_json(nlohmann::json& out, const FollowingQueue::Link& link);

} // namespace traffic
