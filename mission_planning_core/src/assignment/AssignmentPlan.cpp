#include "AssignmentPlan.hpp"

#include "AssignmentSolver.hpp"
#include "PartialAssignment.hpp"

#include <algorithm>
#include <map>
#include <string_view>
#include <utility>

namespace mission_planning_core::assignment {
namespace {

using Owners = std::map<std::string_view, QueueRank>;
using Routes = std::vector<estimation::RouteOption>;

WaitReason waiting_reason(const estimation::MissionRoutes& mission, const Owners& owners,
                          AssignmentStatus status, AssignmentResource resource) {
    if (mission.by_resource.empty() && mission.unavailable != WaitReason::MissingEstimate)
        return mission.unavailable;
    if (status == AssignmentStatus::NeedsEstimates) return WaitReason::MissingEstimate;
    if (mission.by_resource.empty()) return WaitReason::TimeLimit;
    for (const auto& [resource_id, route] : mission.by_resource) {
        // В решённой группе все кандидаты оставшейся заявки уже назначены.
        const auto owner = owners.find(resource_id);
        if (owner == owners.end()) return WaitReason::TimeLimit;
        if (owner->second >= mission.rank)
            return resource == AssignmentResource::Robot ? WaitReason::RobotAssignedElsewhere
                                                         : WaitReason::SlotAssignedElsewhere;
    }
    return WaitReason::HigherPriority;
}

std::vector<WaitingMission> waiting_missions(const estimation::EstimateBatch& batch,
                                             const AssignmentResult& result) {
    Owners owners;
    for (const auto& assignment : result.assignments) {
        const auto& pair = assignment.candidate;
        owners.emplace(resource_id(pair, batch.resource), batch.missions.at(pair.mission_id).rank);
    }
    std::vector<WaitingMission> waiting;
    auto assigned = result.assignments.begin();
    for (const auto& [id, mission] : batch.missions) {
        if (assigned != result.assignments.end() && assigned->candidate.mission_id == id)
            ++assigned;
        else
            waiting.push_back({id, waiting_reason(mission, owners, result.status, batch.resource)});
    }
    return waiting;
}

void request(AssignmentResult& result, EstimateRequest kind, std::vector<Candidate> needed,
             const estimation::EstimateBatch& batch) {
    result.on_time_limit = TimeLimitFallback{std::exchange(result.assignments, {}), std::move(result.waiting)};
    result.status = AssignmentStatus::NeedsEstimates;
    result.estimate_request = kind;
    result.estimates_needed = std::move(needed);
    result.waiting = waiting_missions(batch, result);
}

void record_group(const Routes& selected, Routes& pending, AssignmentResult& result) {
    if (std::ranges::any_of(selected, [](const auto& route) {
            return std::holds_alternative<ApproachLowerBound>(route.estimate);
        })) {
        pending.insert(pending.end(), selected.begin(), selected.end());
        return;
    }

    // Решение группы проверено целиком. Между добавлениями не прерываемся.
    for (const auto& route : selected)
        result.assignments.push_back({route.candidate, std::get<ApproachCost>(route.estimate)});
}

} // namespace

AssignmentResult plan(const AssignmentProblem& problem,
                      std::span<const PairEstimate> estimates, TimeBudget budget,
                      AssignmentCheckpoint checkpoint) {
    const auto& prepared = problem.prepared;
    const estimation::EstimateSelector selector;
    auto batch = selector.collect(problem, estimates, budget);
    AssignmentResult result;
    result.source = prepared.source;
    result.missing_masses = prepared.missing_masses;
    Routes pending;
    AssignmentSolver solver(prepared.source, problem.resource, budget, std::move(checkpoint));
    try {
        for (const auto& group : independent_groups(problem, batch, budget)) {
            budget.check();
            if (group.missing_initial) continue;
            auto routes = batch.best_approaches(group.queue, budget);
            record_group(solver.solve(group.queue, std::move(routes)), pending, result);
        }
    } catch (const TimeLimitReached&) {
        result.status = AssignmentStatus::Partial;
        result.checkpoint = solver.interrupted_search();
    }

    std::ranges::sort(result.assignments, {}, [](const Assignment& item) {
        return std::string_view(item.candidate.mission_id);
    });
    result.waiting = waiting_missions(batch, result);
    if (result.status == AssignmentStatus::Partial || (batch.missing.empty() && pending.empty()))
        return result;

    if (budget.expired()) {
        result.status = AssignmentStatus::Partial;
        return result;
    }
    if (!batch.missing.empty()) {
        request(result, EstimateRequest::Initial, std::move(batch.missing), batch);
    } else {
        auto needed = selector.refinements(batch, prepared.queue, pending);
        request(result, EstimateRequest::WithTraffic, std::move(needed), batch);
    }
    if (budget.expired()) return std::move(result).finish_at_time_limit();
    return result;
}

} // namespace mission_planning_core::assignment
