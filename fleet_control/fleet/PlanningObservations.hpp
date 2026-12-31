#pragma once

#include "fms_types.pb.h"
#include "planning/snapshots/BuildSnapshots.hpp"

#include <variant>

namespace fleet_control::planning::snapshots {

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
