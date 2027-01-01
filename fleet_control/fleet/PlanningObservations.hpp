#pragma once

#include "fms_types.pb.h"
#include "planning/snapshots/BuildSnapshots.hpp"
#include "planning/metrics/Timeline.hpp"

#include <variant>

namespace fleet_control::planning::snapshots {

[[nodiscard]] bool motion_blocked_except_pause(const fms::v1::RobotStatus& status);

[[nodiscard]] std::optional<metrics::Order> order_timing(const std::string& instance, const fms::v1::RobotStatus& status);

// Статус может меняться без нового State. Одинаковый header сохраняет право
// передать изменение связи или паспорта. Давность самого наблюдения не обновится.
[[nodiscard]] bool older_reading(const fms::v1::RobotStatus& next, const fms::v1::RobotStatus& previous);

using ReadFailure = std::variant<Problem, robot::RobotIssue>;

[[nodiscard]] std::expected<LiveState, ReadFailure>
read_live_state(std::string dispatch_instance, const robot::RobotProfile& profile,
                const fms::v1::RobotStatus& status);

// Запись о выданном маршруте Control. Идентификаторы не восстанавливаем из текущей позиции.
struct IssuedMove {
    traffic_planning_core::ExecutionState route;
    std::string mission_id;
    std::uint32_t order_update{};
    std::uint32_t attempt{};
};

[[nodiscard]] std::expected<ConfirmedMove, Problem>
confirm_move(const IssuedMove& issued, const fms::v1::MissionStatus& status);

} // namespace fleet_control::planning::snapshots
