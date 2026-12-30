#pragma once

#include "TimeBudget.hpp"
#include "mission_planning_core/AssignmentResult.hpp"

namespace mission_planning_core::candidates {

class CandidateFilter {
public:
    [[nodiscard]] CandidateSet prepare(const AssignmentSnapshot& snapshot, TimeBudget budget = {}) const;
};

} // namespace mission_planning_core::candidates
