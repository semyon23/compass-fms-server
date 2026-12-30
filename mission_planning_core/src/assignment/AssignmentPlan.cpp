#include "AssignmentPlan.hpp"

#include "AssignmentSolver.hpp"
#include "estimation/EstimateSelector.hpp"

#include <map>
#include <string_view>
#include <utility>

namespace mission_planning_core::assignment {
namespace {

using Owners = std::map<std::string_view, QueueRank>;

WaitReason waiting_reason(const estimation::MissionRoutes& mission, const Owners& owners,
                          AssignmentStatus status) {
    if (mission.by_robot.empty()) return mission.unavailable;
    if (status == AssignmentStatus::NeedsEstimates) return WaitReason::MissingEstimate;
    // При максимальном потоке все потенциальные исполнители оставшейся заявки уже распределены.
    for (const auto& [robot, route] : mission.by_robot)
        if (owners.at(robot) >= mission.rank) return WaitReason::RobotAssignedElsewhere;
    return WaitReason::HigherPriority;
}

std::vector<WaitingMission> waiting_missions(estimation::EstimateBatch batch, const AssignmentResult& result) {
    Owners owners;
    for (const auto& assignment : result.assignments) {
        const auto& pair = assignment.candidate;
        owners.emplace(pair.robot_id, batch.missions.at(pair.mission_id).rank);
        batch.missions.erase(pair.mission_id);
    }

    std::vector<WaitingMission> waiting;
    for (const auto& [id, mission] : batch.missions)
        waiting.push_back({id, waiting_reason(mission, owners, result.status)});
    return waiting;
}

void request(AssignmentResult& result, EstimateRequest kind, std::vector<Candidate> needed) {
    result.status = AssignmentStatus::NeedsEstimates;
    result.estimate_request = kind;
    result.estimates_needed = std::move(needed);
}

void select(AssignmentResult& result, estimation::EstimateBatch& batch, std::span<const QueueEntry> queue) {
    if (!batch.missing.empty())
        return request(result, EstimateRequest::Initial, std::move(batch.missing));

    const auto selected = AssignmentSolver{}.solve(queue, batch.best_approaches());
    auto needed = estimation::EstimateSelector{}.refinements(batch, queue, selected);
    if (!needed.empty())
        return request(result, EstimateRequest::WithTraffic, std::move(needed));

    // Победитель уже проверен. Реальное время остальных не может быть меньше их нижней границы.
    for (const auto& route : selected)
        result.assignments.push_back({route.candidate, std::get<ApproachCost>(route.estimate)});
}

} // namespace

AssignmentResult plan(const AssignmentSnapshot& snapshot, const CandidateSet& prepared,
                      std::span<const PairEstimate> estimates) {
    auto batch = estimation::EstimateSelector{}.collect(snapshot, prepared, estimates);
    AssignmentResult result;
    result.source = prepared.source;
    result.missing_masses = prepared.missing_masses;
    select(result, batch, prepared.queue);
    result.waiting = waiting_missions(std::move(batch), result);
    return result;
}

} // namespace mission_planning_core::assignment
