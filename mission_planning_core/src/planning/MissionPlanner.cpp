#include "mission_planning_core/MissionPlanner.hpp"

#include "Validation.hpp"
#include "assignment/AssignmentPlan.hpp"
#include "candidates/CandidateFilter.hpp"
#include "priority/QueuePolicy.hpp"

#include <algorithm>

namespace mission_planning_core {
namespace {

std::vector<MissingLoadMass> missing_masses(const AssignmentSnapshot& snapshot) {
    std::vector<MissingLoadMass> missing;
    for (const auto& mission : snapshot.missions) {
        const auto& steps = mission.requirements.steps;
        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& operations = steps[i].load_operations;
            for (std::size_t j = 0; j < operations.size(); ++j) {
                if (!operations[j].load.mass_kg) missing.push_back({mission.mission_id, i, j});
            }
        }
    }
    std::ranges::stable_sort(missing, {}, &MissingLoadMass::mission_id);
    return missing;
}

CandidateSet prepare(const AssignmentSnapshot& snapshot, const PlanningOptions& options) {
    auto result = candidates::CandidateFilter{}.prepare(snapshot);
    result.queue = priority::QueuePolicy{}.order(snapshot, options);
    result.missing_masses = missing_masses(snapshot);
    return result;
}

} // namespace

std::expected<CandidateSet, PlanningError>
MissionPlanner::prepare_candidates(const AssignmentSnapshot& snapshot, const PlanningOptions& options) const {
    if (const auto valid = planning::validate(snapshot, {}, options); !valid)
        return std::unexpected(valid.error());
    return prepare(snapshot, options);
}

std::expected<AssignmentResult, PlanningError>
MissionPlanner::assign(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
                       const PlanningOptions& options) const {
    if (const auto valid = planning::validate(snapshot, estimates, options); !valid)
        return std::unexpected(valid.error());

    return assignment::plan(snapshot, prepare(snapshot, options), estimates);
}

std::expected<QueueReview, PlanningError>
MissionPlanner::review_confirmed(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
                                 const ConfirmedAssignments& confirmed) const {
    if (confirmed.source != snapshot.id) return std::unexpected(PlanningError::SnapshotMismatch);
    if (const auto valid = planning::validate(snapshot, estimates, {}); !valid)
        return std::unexpected(valid.error());
    if (confirmed.assignments.empty()) return QueueReview{snapshot.id, {}};

    const auto eligible = candidates::CandidateFilter{}.prepare(snapshot);
    return priority::QueuePolicy{}.review(snapshot, eligible.candidates, estimates, confirmed);
}

} // namespace mission_planning_core
