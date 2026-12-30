#pragma once

#include "TimeBudget.hpp"
#include "mission_planning_core/MissionPlanner.hpp"

#include <set>

namespace mission_planning_core::planning {

[[nodiscard]] bool valid_arrivals(std::span<const Arrival> arrivals);
[[nodiscard]] bool valid_load_positions(const RobotSnapshot& robot);
[[nodiscard]] bool valid_cost(const PairEstimate& estimate);

template<class KnownCandidate>
[[nodiscard]] std::expected<void, PlanningError>
validate_estimates(const SnapshotId& source, std::span<const PairEstimate> estimates,
                   TimeBudget budget, KnownCandidate known) {
    std::set<Candidate> seen;
    for (const auto& estimate : estimates) {
        budget.check_periodically(seen.size());
        if (estimate.source != source) return std::unexpected(PlanningError::SnapshotMismatch);
        if (!known(estimate.candidate))
            return std::unexpected(PlanningError::UnknownCandidate);
        if (!seen.insert(estimate.candidate).second)
            return std::unexpected(PlanningError::DuplicateEstimate);
        if (!valid_cost(estimate)) return std::unexpected(PlanningError::InvalidEstimate);
    }
    return {};
}

[[nodiscard]] std::expected<void, PlanningError>
validate(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
         const PlanningOptions& options);

} // namespace mission_planning_core::planning
