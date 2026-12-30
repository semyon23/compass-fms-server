#pragma once

#include "mission_planning_core/AssignmentResult.hpp"

#include <span>

namespace mission_planning_core::assignment {

[[nodiscard]] AssignmentResult plan(const AssignmentSnapshot& snapshot, const CandidateSet& prepared,
                                    std::span<const PairEstimate> estimates);

} // namespace mission_planning_core::assignment
