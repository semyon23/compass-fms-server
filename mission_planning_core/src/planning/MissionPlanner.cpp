#include "mission_planning_core/MissionPlanner.hpp"

#include "TimeBudget.hpp"
#include "Validation.hpp"
#include "allocation/SlotAllocator.hpp"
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
        std::size_t visit = 0;
        for (std::size_t i = 0; i < steps.size(); ++i) {
            if (i && !steps[i].continues_visit) ++visit;
            const auto& operations = steps[i].load_operations;
            for (std::size_t j = 0; j < operations.size(); ++j) {
                if (!operations[j].load.mass_kg) missing.push_back({mission.mission_id, visit, j + steps[i].continues_visit});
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

AssignmentProblem mission_problem(const AssignmentSnapshot& snapshot, const PlanningOptions& options) {
    AssignmentProblem problem{AssignmentResource::Robot, prepare(snapshot, options), {}, {}};
    const TimeBudget budget(options.time_limit_reached);
    for (const auto& mission : snapshot.missions) {
        const auto reason = mission.requested_robot_id ? WaitReason::RequestedRobotUnavailable
                                                       : WaitReason::NoAvailableRobot;
        problem.unavailable.emplace(mission.mission_id, reason);
        for (const auto& step : mission.requirements.steps) {
            for (const auto& arrival : step.arrivals) {
                budget.check_periodically(problem.destinations.size());
                problem.destinations.push_back({mission.mission_id, step.target_id, arrival.node_id});
            }
        }
    }
    return problem;
}

template<class Request>
AssignmentResult deferred(const SnapshotId& source, const std::vector<Request>& requests,
                          std::string Request::* id) {
    AssignmentResult result;
    result.source = source;
    result.status = AssignmentStatus::Partial;
    for (const auto& request : requests)
        result.waiting.push_back({request.*id, WaitReason::TimeLimit});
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

    auto problem = mission_problem(snapshot, options);
    auto result = assignment::plan(problem, estimates, TimeBudget(options.time_limit_reached), std::move(checkpoint));
    result.exclusions = std::move(problem.prepared.exclusions);
    result.queue = std::move(problem.prepared.queue);
    return result;
} catch (const TimeLimitReached&) {
    auto result = deferred(snapshot.id, snapshot.missions, &MissionRequest::mission_id);
    result.missing_masses = missing_masses(snapshot);
    return result;
}

std::expected<AssignmentResult, PlanningError>
MissionPlanner::allocate_slots(const SlotSnapshot& snapshot, std::span<const PairEstimate> estimates,
                               const PlanningOptions& options, AssignmentCheckpoint checkpoint) const try {
    const TimeBudget budget(options.time_limit_reached);
    const auto problem = allocation::SlotAllocator{}.prepare(snapshot, estimates, budget);
    if (!problem) return std::unexpected(problem.error());
    return assignment::plan(*problem, estimates, budget, std::move(checkpoint));
} catch (const TimeLimitReached&) {
    return deferred(snapshot.id, snapshot.requests, &SlotRequest::request_id);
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
