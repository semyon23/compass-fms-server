#include "EstimateSelector.hpp"

#include <algorithm>
#include <string_view>
#include <tuple>
#include <utility>

namespace mission_planning_core::estimation {
namespace {

// Оценка сама по себе не даёт допуск. Сопоставляем её с конкретным подъездом после фильтра.
std::vector<const PairEstimate*> match_estimates(std::span<const Candidate> candidates,
                                                std::span<const PairEstimate> estimates, TimeBudget budget) {
    std::vector<const PairEstimate*> matched(candidates.size());
    std::size_t checked = 0;
    for (const auto& estimate : estimates) {
        budget.check_periodically(checked++);
        const auto it = std::ranges::lower_bound(candidates, estimate.candidate);
        if (it != candidates.end() && *it == estimate.candidate)
            matched[it - candidates.begin()] = &estimate;
    }
    return matched;
}

auto approach_key(const RouteOption& route) {
    const auto cost = route.best_case();
    return std::tuple{cost.time, cost.empty_distance_m, std::string_view(route.candidate.arrival_node_id)};
}

void consider(MissionRoutes& mission, RouteOption route) {
    const auto id = route.candidate.robot_id;
    const auto current = mission.by_robot.find(id);
    if (current == mission.by_robot.end()) {
        mission.by_robot.emplace(id, std::move(route));
    } else if (approach_key(route) < approach_key(current->second)) {
        current->second = std::move(route);
    }
}

void collect_approach(EstimateBatch& batch, const Candidate& candidate, const PairEstimate* estimate) {
    auto& mission = batch.missions.at(candidate.mission_id);
    const auto* value = estimate ? &estimate->value : nullptr;
    if (const auto* cost = std::get_if<ApproachCost>(value))
        return consider(mission, {candidate, *cost});
    if (const auto* bound = std::get_if<ApproachLowerBound>(value))
        return consider(mission, {candidate, *bound});

    const auto* issue = std::get_if<EstimateIssue>(value);
    if (issue && *issue == EstimateIssue::TemporarilyBlocked) {
        if (mission.unavailable != WaitReason::MissingEstimate)
            mission.unavailable = WaitReason::TemporarilyBlocked;
    } else if (issue && *issue == EstimateIssue::NoPathInWindow) {
        if (mission.unavailable != WaitReason::MissingEstimate && mission.unavailable != WaitReason::TemporarilyBlocked)
            mission.unavailable = WaitReason::NoPathInWindow;
    } else {
        batch.missing.push_back(candidate);
        mission.unavailable = WaitReason::MissingEstimate;
    }
}

} // namespace

std::vector<RouteOption> EstimateBatch::best_approaches(std::span<const QueueEntry> group,
                                                       TimeBudget budget) const {
    std::vector<RouteOption> routes;
    std::size_t count = 0;
    for (const auto& entry : group) count += missions.at(entry.mission_id).by_robot.size();
    routes.reserve(count);
    for (const auto& entry : group) {
        for (const auto& [robot, route] : missions.at(entry.mission_id).by_robot) {
            budget.check_periodically(routes.size());
            routes.push_back(route);
        }
    }
    return routes;
}

EstimateBatch EstimateSelector::collect(const AssignmentSnapshot& snapshot, const CandidateSet& prepared,
                                         std::span<const PairEstimate> estimates, TimeBudget budget) const {
    EstimateBatch batch;
    for (const auto& entry : prepared.queue)
        batch.missions.emplace(entry.mission_id, MissionRoutes{entry.rank, WaitReason::NoAvailableRobot, {}});
    for (const auto& mission : snapshot.missions)
        if (mission.requested_robot_id)
            batch.missions.at(mission.mission_id).unavailable = WaitReason::RequestedRobotUnavailable;

    const auto matched = match_estimates(prepared.candidates, estimates, budget);
    for (std::size_t i = 0; i < prepared.candidates.size(); ++i) {
        budget.check_periodically(i);
        collect_approach(batch, prepared.candidates[i], matched[i]);
    }
    return batch;
}

std::vector<Candidate> EstimateSelector::refinements(const EstimateBatch& batch,
                                                     std::span<const QueueEntry> queue,
                                                     std::span<const RouteOption> selected) const {
    std::map<std::string_view, const Candidate*> pending;
    for (const auto& route : selected)
        if (std::holds_alternative<ApproachLowerBound>(route.estimate))
            pending.emplace(route.candidate.mission_id, &route.candidate);

    if (pending.empty()) return {};
    std::vector<Candidate> needed;
    needed.reserve(pending.size());
    for (const auto& entry : queue) {
        const auto it = pending.find(entry.mission_id);
        if (it != pending.end()) needed.push_back(*it->second);
    }
    // Порядок уточнения не меняет приоритет для последующего назначения.
    std::ranges::stable_sort(needed, {}, [&](const Candidate& candidate) {
        const auto& mission = batch.missions.at(candidate.mission_id);
        return std::pair{mission.rank, mission.by_robot.size()};
    });
    return needed;
}

} // namespace mission_planning_core::estimation
