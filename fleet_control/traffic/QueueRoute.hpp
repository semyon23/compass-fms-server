#pragma once

#include "traffic/GroupDetour.hpp"

namespace traffic {

// Проверка свободного префикса одинакова для попутной и встречной очереди.
[[nodiscard]] GateResult checked_approach(const Graph& graph, std::span<const TrafficOccupant> fleet,
    std::span<const ProtectedRoute> held, const ProtectedRoute& path, std::size_t count);

// Лидер уже получил base. Это сравнение не меняет ни очередь, ни резервы.
struct QueueRoute {
    const Graph& graph;
    const GrantWindow& window;
    std::span<const TrafficOccupant> fleet;
    std::span<const ProtectedRoute> held;
    const DepartureOrder& order;
    const DetourObservation& motion;
    std::span<const ProtectedRoute> waiting; // Подтверждённые остановки на границах base.

    enum class Action { Detour, Wait, Approach };
    struct Estimate {
        GroupTurn::Cost group; // Последний выезд и сумма задержек всей очереди.
        Time delay;            // Ожидание рассматриваемого робота.

        // Сравниваем два пути одного робота при одном порядке проезда.
        [[nodiscard]] Time extra_delay(const Estimate& detour) const;
        [[nodiscard]] bool beats(const Estimate& detour, Time left) const;
    };
    struct Limit {
        Time left;             // Остаток исходного срока в миллисекундах.
        bool continuing;       // Уже согласованное ожидание у той же границы.
    };
    struct Decision {
        Action action = Action::Detour;
        std::optional<Estimate> wait, approach;
        Estimate detour;
        Time budget{};         // Выигрыш короткого пути с ограничением по времени.
        Time available{};      // Сколько из него ещё доступно.
        std::vector<std::string> bypasses; // Ключи выданных независимых объездов.
        bool kept{};           // Действует прежнее решение без нового ожидания.
        std::size_t advance{};
    };

    // can_hold проверяет место остановки и встречные заявки. Для подъезда
    // дополнительно проверяем весь префикс по габаритам и действующим base.
    using CanHold = std::function<bool(std::size_t offset)>;
    [[nodiscard]] std::optional<Decision> compare(const ProtectedRoute& wanted,
        const routing::Route& via, std::size_t free_edges, const CanHold& can_hold,
        Limit limit = {kForever, false}) const;
};

} // namespace traffic
