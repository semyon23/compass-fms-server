#pragma once

#include "TimeBudget.hpp"
#include "model/AssignmentProblem.hpp"
#include "mission_planning_core/MissionPlanner.hpp"

namespace mission_planning_core::allocation {

class SlotAllocator {
public:
    [[nodiscard]] std::expected<AssignmentProblem, PlanningError>
    prepare(const SlotSnapshot& snapshot, std::span<const PairEstimate> estimates, TimeBudget budget) const;
};

} // namespace mission_planning_core::allocation
