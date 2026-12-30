#include "AssignmentPlan.hpp"

#include "AssignmentSolver.hpp"

#include <algorithm>
#include <map>
#include <string_view>
#include <tuple>
#include <utility>

namespace mission_planning_core::assignment {
namespace {

using Owners = std::map<std::string_view, QueueRank>;

struct Job {
    QueueRank rank;
    WaitReason unavailable;
    std::map<std::string_view, Assignment> routes;

    void consider(const Candidate& candidate, const ApproachCost& cost) {
        const auto key = [](const ApproachCost& approach, const Candidate& pair) {
            return std::tie(approach.time, approach.empty_distance_m, pair.arrival_node_id);
        };
        const auto [it, inserted] = routes.try_emplace(candidate.robot_id, candidate, cost);
        auto& current = it->second;
        if (!inserted && key(cost, candidate) < key(current.approach, current.candidate))
            current = {candidate, cost};
    }

    WaitReason waiting_reason(const Owners& owners, AssignmentStatus status) const {
        if (routes.empty()) return unavailable;
        if (status == AssignmentStatus::NeedsEstimates) return WaitReason::MissingEstimate;
        // При максимальном потоке у оставшейся заявки нет свободного доступного исполнителя.
        for (const auto& route : routes)
            if (owners.at(route.first) >= rank) return WaitReason::RobotAssignedElsewhere;
        return WaitReason::HigherPriority;
    }
};

using Jobs = std::map<std::string_view, Job>;

Jobs waiting_jobs(const AssignmentSnapshot& snapshot, std::span<const QueueEntry> queue) {
    Jobs jobs;
    for (const auto& entry : queue)
        jobs.emplace(entry.mission_id, Job{entry.rank, WaitReason::NoAvailableRobot, {}});
    for (const auto& mission : snapshot.missions)
        if (mission.requested_robot_id)
            jobs.at(mission.mission_id).unavailable = WaitReason::RequestedRobotUnavailable;
    return jobs;
}

// Оценка сама по себе не даёт допуск. Сопоставляем её с конкретным подъездом после фильтра.
std::vector<const PairEstimate*> match_estimates(std::span<const Candidate> candidates,
                                                std::span<const PairEstimate> estimates) {
    std::vector<const PairEstimate*> matched(candidates.size());
    for (const auto& estimate : estimates) {
        const auto it = std::ranges::lower_bound(candidates, estimate.candidate);
        if (it != candidates.end() && *it == estimate.candidate)
            matched[it - candidates.begin()] = &estimate;
    }
    return matched;
}

std::vector<Candidate> collect_routes(Jobs& jobs, std::span<const Candidate> candidates,
                                      std::span<const PairEstimate> estimates) {
    const auto matched = match_estimates(candidates, estimates);
    std::vector<Candidate> needed;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& candidate = candidates[i];
        auto& job = jobs.at(candidate.mission_id);
        const auto* value = matched[i] ? &matched[i]->value : nullptr;
        if (const auto* cost = std::get_if<ApproachCost>(value)) {
            job.consider(candidate, *cost);
            continue;
        }

        const auto* issue = std::get_if<EstimateIssue>(value);
        if (issue && *issue == EstimateIssue::TemporarilyBlocked) {
            if (job.unavailable != WaitReason::MissingEstimate) job.unavailable = WaitReason::TemporarilyBlocked;
        } else if (issue && *issue == EstimateIssue::NoPathInWindow) {
            if (job.unavailable != WaitReason::TemporarilyBlocked && job.unavailable != WaitReason::MissingEstimate)
                job.unavailable = WaitReason::NoPathInWindow;
        } else {
            needed.push_back(candidate);
            job.unavailable = WaitReason::MissingEstimate;
        }
    }
    return needed;
}

std::vector<Assignment> best_approaches(const Jobs& jobs) {
    std::vector<Assignment> routes;
    for (const auto& [id, job] : jobs)
        for (const auto& [robot, route] : job.routes) routes.push_back(route);
    return routes;
}

std::vector<WaitingMission> waiting_missions(Jobs jobs, const AssignmentResult& result) {
    Owners owners;
    for (const auto& assignment : result.assignments) {
        const auto& pair = assignment.candidate;
        owners.emplace(pair.robot_id, jobs.at(pair.mission_id).rank);
        jobs.erase(pair.mission_id);
    }

    std::vector<WaitingMission> waiting;
    for (const auto& [id, job] : jobs)
        waiting.push_back({std::string(id), job.waiting_reason(owners, result.status)});
    return waiting;
}

} // namespace

AssignmentResult plan(const AssignmentSnapshot& snapshot, const CandidateSet& prepared,
                      std::span<const PairEstimate> estimates) {
    auto jobs = waiting_jobs(snapshot, prepared.queue);
    AssignmentResult result;
    result.source = prepared.source;
    result.missing_masses = prepared.missing_masses;
    result.estimates_needed = collect_routes(jobs, prepared.candidates, estimates);
    if (result.estimates_needed.empty())
        result.assignments = AssignmentSolver{}.solve(prepared.queue, best_approaches(jobs));
    else
        result.status = AssignmentStatus::NeedsEstimates;
    result.waiting = waiting_missions(std::move(jobs), result);
    return result;
}

} // namespace mission_planning_core::assignment
