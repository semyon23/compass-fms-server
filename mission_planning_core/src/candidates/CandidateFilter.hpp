#pragma once

#include "mission_planning_core/AssignmentResult.hpp"

namespace mission_planning_core::candidates {

class CandidateFilter {
public:
    [[nodiscard]] CandidateSet prepare(const AssignmentSnapshot& snapshot) const;
};

} // namespace mission_planning_core::candidates
