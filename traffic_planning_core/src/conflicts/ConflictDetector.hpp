#pragma once

#include "traffic_planning_core/model/Conflicts.hpp"

#include <span>
#include <string_view>

namespace traffic_planning_core::conflicts {

struct Alternative {
    std::string_view robot_id;
    std::span<const PlannedReservation> path;
};

// Пока идёт сравнение, учитываем связи и исходных путей, и проверяемых продолжений.
ConflictGraph detect(const ReservationTable& table, Milliseconds now, std::span<const RequiredExit> exits,
                     std::span<const Alternative> alternatives = {});

// Первая прямая связь этого робота вне его группы в том же порядке, что и в detect.
std::optional<std::string> first_external_dependency(
    const ReservationTable& table, Milliseconds now, std::span<const RequiredExit> exits,
    std::span<const Alternative> alternatives, const std::string& robot_id, std::span<const std::string> sorted_members);

} // namespace traffic_planning_core::conflicts
