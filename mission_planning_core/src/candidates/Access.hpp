#pragma once

#include "mission_planning_core/AssignmentResult.hpp"

#include <optional>

namespace mission_planning_core::candidates {

[[nodiscard]] std::optional<ExclusionReason> robot_denial(const RobotSnapshot& robot, MissionType type);
[[nodiscard]] bool supports(const RobotCapabilities& robot, const ActionSignature& action);
[[nodiscard]] std::optional<ExclusionReason>
station_denial(const RobotSnapshot& robot, const StationRequirements& station,
               const std::vector<ActionSignature>& actions);

} // namespace mission_planning_core::candidates
