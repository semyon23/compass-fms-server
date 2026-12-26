#pragma once

#include "traffic/DepartureComparison.hpp"
#include "traffic/FixedRouteGate.hpp"

namespace traffic {

// Заявка за участником встречной очереди. Нужна только для оценки задержки.
// path начинается на границе выданной base и заканчивается после съезда.
struct QueueApproach {
    std::size_t leader;
    ProtectedRoute path;
    Time available_ms;
};

struct QueueRequest {
    const ProtectedRoute& base;
    const ProtectedRoute& wanted;
    const DetourObservation& observation;
    std::uint32_t revision;
    std::function<bool(std::uint32_t)> can_hold;
};

// Ищем ближайший свободный съезд. В прогноз входит только подтверждённый
// подъезд по текущему заказу. Заявка не получает место во встречной очереди.
[[nodiscard]] std::optional<QueueApproach> queue_approach(
    const GrantWindow&, const DepartureGeometry&, std::span<const ProtectedRoute> held,
    std::span<const StoppedPassage> group, std::size_t leader, const QueueRequest&);

// Выбираем предложение на одном снимке. Повторный допуск и выдача остаются
// у владельца резерва. При равенстве сохраняем прежний вариант.
void choose_departure(const GrantWindow&, const DepartureGeometry&,
    std::span<const StoppedPassage> group, std::span<const PassageTiming> bids,
    const PassageExit& first, const DepartureChecks& checks,
    std::span<const QueueApproach> following, DepartureComparison& options);

} // namespace traffic
