#include "mission_planning_core/MissionPlanner.hpp"

#include "TimeBudget.hpp"
#include "Validation.hpp"
#include "assignment/AssignmentPlan.hpp"
#include "candidates/CandidateFilter.hpp"
#include "priority/QueuePolicy.hpp"

#include <algorithm>
#include <utility>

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
    const TimeBudget budget(options.time_limit_reached);
    auto result = candidates::CandidateFilter{}.prepare(snapshot, budget);
    budget.check();
    result.queue = priority::QueuePolicy{}.order(snapshot, options);
    result.missing_masses = missing_masses(snapshot);
    budget.check();
    return result;
}

AssignmentResult deferred(const AssignmentSnapshot& snapshot) {
    AssignmentResult result;
    result.source = snapshot.id;
    result.status = AssignmentStatus::Partial;
    result.missing_masses = missing_masses(snapshot);
    for (const auto& mission : snapshot.missions)
        result.waiting.push_back({mission.mission_id, WaitReason::TimeLimit});
    std::ranges::sort(result.waiting, {}, &WaitingMission::mission_id);
    return result;
}

} // namespace

AssignmentResult AssignmentResult::finish_at_time_limit() && {
    if (status != AssignmentStatus::NeedsEstimates) return std::move(*this);
    if (on_time_limit) {
        assignments = std::move(on_time_limit->assignments);
        waiting = std::move(on_time_limit->waiting);
        on_time_limit.reset();
    }
    status = AssignmentStatus::Partial;
    estimate_request = EstimateRequest::None;
    estimates_needed.clear();
    return std::move(*this);
}

std::expected<CandidateSet, PlanningError>
MissionPlanner::prepare_candidates(const AssignmentSnapshot& snapshot, const PlanningOptions& options) const try {
    if (const auto valid = planning::validate(snapshot, {}, options); !valid)
        return std::unexpected(valid.error());
    return prepare(snapshot, options);
} catch (const TimeLimitReached&) {
    return std::unexpected(PlanningError::TimeLimit);
}

std::expected<AssignmentResult, PlanningError>
MissionPlanner::assign(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
                       const PlanningOptions& options, AssignmentCheckpoint checkpoint) const try {
    if (const auto valid = planning::validate(snapshot, estimates, options); !valid)
        return std::unexpected(valid.error());

    return assignment::plan(snapshot, prepare(snapshot, options), estimates,
                            TimeBudget(options.time_limit_reached), std::move(checkpoint));
} catch (const TimeLimitReached&) {
    return deferred(snapshot);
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
