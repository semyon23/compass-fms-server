#pragma once

#include "traffic/FixedRouteGate.hpp"
#include "traffic/GrantTiming.hpp"
#include "traffic/ParkingExit.hpp"

#include <functional>

namespace traffic {

// Для въезда в общую точку нужен выход на следующий шаг.
// Ключ связывает проверку с конкретной попыткой текущего шага.
struct RequiredDeparture {
    std::string arrival_key;
    ProtectedRoute next;
    bool allow_detour;
    ServiceDepartureLimits limits;
};

struct JointBaseIssue {
    enum Kind { Invalid, Conflict, NoExit };
    Kind kind;
    std::string robot;
    bool operator==(const JointBaseIssue&) const = default;
};

// extensions содержит полные предлагаемые base без horizon.
// Проверяем один вариант для всей группы. Резервы не меняем.
[[nodiscard]] std::optional<JointBaseIssue> joint_base_issue(
    const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held,
    std::span<const ProtectedRoute> extensions, std::span<const RequiredDeparture> departures);

// fixed и departures сохраняем для всех вариантов. wanted уже прошла
// обычный выбор границы. can_hold проверяет только новые промежуточные
// остановки по индексу в wanted.nodes. Прежняя base означает ожидание.
// nullopt означает, что согласовать группу на этом снимке нельзя.
[[nodiscard]] std::optional<ProtectedRoute> longest_safe_base(
    const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held,
    std::span<const ProtectedRoute> fixed, const ProtectedRoute& wanted,
    std::span<const RequiredDeparture> departures, const std::function<bool(std::size_t)>& can_hold);

// Выбираем границу до создания команды. При отказе не меняем предложение.
bool fit_joint_grant(const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held, std::span<const RequiredDeparture> exits,
    ProtectedRoute& grant, const std::function<bool(std::size_t)>& can_hold,
    std::vector<std::string>& protected_arrivals);

// Ключи нужны для повторной проверки после записи в журнал.
// Пустой список разрешает выдачу без соседей. nullopt запрещает выдачу.
[[nodiscard]] inline std::optional<std::vector<std::string>> admit_joint_grant(
    GrantKind kind, auto&& fit_exits, auto&& check_window) {
    std::vector<std::string> guards;
    // При восстановлении сначала ограничиваем путь у перекрёстка.
    // Проверяем только участок, который действительно попадёт в base.
    const bool recovery = kind == GrantKind::Recovery;
    if (recovery && !check_window()) return std::nullopt;
    if (!fit_exits(guards)) return std::nullopt;
    // Обычную выдачу проверяем после выбора безопасной остановки.
    if (!recovery && !check_window()) return std::nullopt;
    return guards;
}

// После резервирования разрешено только подтвердить прежнее решение или ждать.
bool joint_grant_clear(const Graph& graph, routing::Router& router, std::span<const TrafficOccupant> fleet,
    const std::map<std::string, ProtectedRoute>& held, std::span<const RequiredDeparture> exits,
    std::span<const std::string> protected_arrivals);

} // namespace traffic
