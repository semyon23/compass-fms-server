#pragma once

#include "TimeBudget.hpp"
#include "mission_planning_core/AssignmentResult.hpp"

#include <span>

namespace mission_planning_core::assignment {

[[nodiscard]] AssignmentResult plan(const AssignmentSnapshot& snapshot, const CandidateSet& prepared,
                                    std::span<const PairEstimate> estimates, TimeBudget budget,
                                    AssignmentCheckpoint checkpoint);

} // namespace mission_planning_core::assignment
