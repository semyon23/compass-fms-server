#include "Validation.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace mission_planning_core::planning {
namespace {

struct SnapshotIndex {
    std::unordered_set<std::string_view> robots;
    std::unordered_map<std::string_view, const MissionStep*> first_targets;
};

bool valid_target(const MissionStep& step) {
    return !step.target_id.empty() && valid_arrivals(step.arrivals);
}

} // namespace

bool valid_arrivals(std::span<const Arrival> arrivals) {
    if (arrivals.empty()) return false;
    std::unordered_set<std::string_view> nodes;
    for (const auto& arrival : arrivals) {
        if (arrival.node_id.empty() || !nodes.insert(arrival.node_id).second) return false;
    }
    return true;
}

bool valid_load_positions(const RobotSnapshot& robot) {
    std::unordered_set<std::string_view> positions;
    for (const auto& position : robot.capabilities.load_positions)
        if (position.empty() || !positions.insert(position).second) return false;
    return true;
}

namespace {

std::expected<SnapshotIndex, PlanningError> index_snapshot(const AssignmentSnapshot& snapshot, TimeBudget budget) {
    if (snapshot.id.map_id.empty()) return std::unexpected(PlanningError::MissingMapId);

    SnapshotIndex index;
    for (const auto& robot : snapshot.robots) {
        budget.check_periodically(index.robots.size());
        if (robot.robot_id.empty()) return std::unexpected(PlanningError::MissingRobotId);
        if (!index.robots.insert(robot.robot_id).second)
            return std::unexpected(PlanningError::DuplicateRobotId);
        if (!valid_load_positions(robot)) return std::unexpected(PlanningError::InvalidLoadPosition);
    }
    for (const auto& mission : snapshot.missions) {
        budget.check_periodically(index.first_targets.size());
        if (mission.mission_id.empty()) return std::unexpected(PlanningError::MissingMissionId);
        if (mission.queued_at > snapshot.calculation_time)
            return std::unexpected(PlanningError::InvalidQueueTime);
        if (mission.priority < MissionPriority::Low || mission.priority > MissionPriority::Critical)
            return std::unexpected(PlanningError::InvalidPriority);
        if (mission.requested_robot_id && mission.requested_robot_id->empty())
            return std::unexpected(PlanningError::InvalidRequestedRobotId);
        const auto& steps = mission.requirements.steps;
        if (steps.empty() || !std::ranges::all_of(steps, valid_target))
            return std::unexpected(PlanningError::InvalidTarget);
        for (std::size_t i = 0; i < steps.size(); ++i) {
            const auto& pick = steps[i];
            if (!pick.continues_visit) continue;
            if (!i) return std::unexpected(PlanningError::InvalidTarget);
            const auto& drop = steps[i - 1];
            if (drop.continues_visit || drop.target_id != pick.target_id || drop.arrivals != pick.arrivals ||
                drop.load_operations.size() != 1 || pick.load_operations.size() != 1 ||
                drop.load_operations.front().action != LoadAction::Drop ||
                pick.load_operations.front().action != LoadAction::Pick)
                return std::unexpected(PlanningError::InvalidTarget);
        }
        if (!index.first_targets.emplace(mission.mission_id, &steps.front()).second)
            return std::unexpected(PlanningError::DuplicateMissionId);
    }
    return index;
}

bool references_first_target(const SnapshotIndex& index, const Candidate& candidate) {
    if (!index.robots.contains(candidate.robot_id)) return false;
    const auto target = index.first_targets.find(candidate.mission_id);
    if (target == index.first_targets.end() || target->second->target_id != candidate.target_id)
        return false;
    return std::ranges::contains(target->second->arrivals, candidate.arrival_node_id, &Arrival::node_id);
}

} // namespace

bool valid_cost(const PairEstimate& estimate) {
    if (const auto* bound = std::get_if<ApproachLowerBound>(&estimate.value))
        return bound->time.count() >= 0;
    if (const auto* cost = std::get_if<ApproachCost>(&estimate.value))
        return cost->time.count() >= 0 && std::isfinite(cost->empty_distance_m) &&
               cost->empty_distance_m >= 0;
    return true;
}

std::expected<void, PlanningError>
validate(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
         const PlanningOptions& options) {
    if (options.protection_after_wait.count() < 0)
        return std::unexpected(PlanningError::InvalidProtectionThreshold);
    const TimeBudget budget(options.time_limit_reached);
    budget.check();
    const auto index = index_snapshot(snapshot, budget);
    if (!index) return std::unexpected(index.error());
    std::size_t checked = 0;
    for (const auto& constraint : snapshot.pair_constraints) {
        budget.check_periodically(checked++);
        if (!index->robots.contains(constraint.robot_id) ||
            !index->first_targets.contains(constraint.mission_id) || constraint.reason.empty())
            return std::unexpected(PlanningError::InvalidConstraint);
    }

    return validate_estimates(snapshot.id, estimates, budget, [&](const Candidate& candidate) {
        return references_first_target(*index, candidate);
    });
}

} // namespace mission_planning_core::planning
