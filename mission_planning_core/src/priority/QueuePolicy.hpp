#pragma once

#include "mission_planning_core/MissionPlanner.hpp"

namespace mission_planning_core::priority {

class QueuePolicy {
public:
    [[nodiscard]] std::vector<QueueEntry>
    order(const AssignmentSnapshot& snapshot, const PlanningOptions& options) const;

    // eligible — упорядоченные по Candidate варианты из CandidateFilter.
    [[nodiscard]] std::expected<QueueReview, PlanningError>
    review(const AssignmentSnapshot& snapshot, std::span<const Candidate> eligible,
           std::span<const PairEstimate> estimates, const ConfirmedAssignments& confirmed) const;
};

} // namespace mission_planning_core::priority
