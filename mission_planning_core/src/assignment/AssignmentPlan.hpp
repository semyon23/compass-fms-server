#pragma once

#include "TimeBudget.hpp"
#include "model/AssignmentProblem.hpp"

#include <span>

namespace mission_planning_core::assignment {

[[nodiscard]] AssignmentResult plan(const AssignmentProblem& problem,
                                    std::span<const PairEstimate> estimates, TimeBudget budget,
                                    AssignmentCheckpoint checkpoint);

} // namespace mission_planning_core::assignment
