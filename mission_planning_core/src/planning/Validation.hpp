#pragma once

#include "mission_planning_core/MissionPlanner.hpp"

namespace mission_planning_core::planning {

[[nodiscard]] std::expected<void, PlanningError>
validate(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
         const PlanningOptions& options);

} // namespace mission_planning_core::planning
