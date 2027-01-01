#include "CandidateFilter.hpp"

#include "Access.hpp"
#include "Cargo.hpp"

#include <algorithm>
#include <expected>
#include <map>
#include <string_view>
#include <tuple>

namespace mission_planning_core::candidates {
namespace {

using Reason = ExclusionReason;
using Restrictions = std::map<std::pair<std::string_view, std::string_view>, std::string_view>;

Restrictions restrictions(const AssignmentSnapshot& snapshot, TimeBudget budget) {
    Restrictions index;
    std::size_t checked = 0;
    for (const auto& rule : snapshot.pair_constraints) {
        budget.check_periodically(checked++);
        auto [it, inserted] = index.try_emplace({rule.mission_id, rule.robot_id}, rule.reason);
        if (!inserted && rule.reason < it->second) it->second = rule.reason;
    }
    return index;
}

std::optional<Rejection> eligibility(const RobotSnapshot& robot, const MissionRequest& job,
                                     const Restrictions& excluded) {
    if (const auto denied = robot_denial(robot, job.type)) {
        if (*denied == Reason::MissingStart) return Rejection{*denied};
        return Rejection{*denied, {}, robot.unavailability_reason};
    }
    if (const auto it = excluded.find({job.mission_id, robot.robot_id}); it != excluded.end())
        return Rejection{Reason::PairRestricted, {}, std::string(it->second)};
    for (const auto& required : job.requirements.required_equipment)
        if (!std::ranges::contains(robot.capabilities.equipment, required))
            return Rejection{Reason::MissingEquipment, {}, required};
    return {};
}

std::vector<ActionSignature> actions_for(const MissionStep& step) {
    auto actions = step.required_actions;
    for (const auto& operation : step.load_operations) {
        const auto type = operation.action == LoadAction::Pick ? "pick" : "drop";
        if (!std::ranges::contains(actions, type, &ActionSignature::type))
            actions.push_back({type, ActionScope::Node, {}});
    }
    return actions;
}

std::expected<Approaches, Rejection>
step_approaches(const RobotSnapshot& robot, const MissionStep& step, std::size_t index) {
    const auto actions = actions_for(step);
    for (const auto& action : actions) {
        if (!supports(robot.capabilities, action))
            return std::unexpected(Rejection{Reason::UnsupportedAction, index, action.type});
    }

    Approaches allowed;
    std::optional<Rejection> denied;
    for (const auto& arrival : step.arrivals) {
        if (const auto reason = station_denial(robot, arrival.station, actions)) {
            if (!denied || arrival.node_id < denied->detail)
                denied = Rejection{*reason, index, arrival.node_id};
        } else {
            allowed.push_back(&arrival);
        }
    }
    if (allowed.empty()) return std::unexpected(*denied);
    std::ranges::sort(allowed, {}, &Arrival::node_id);
    return allowed;
}

std::optional<Rejection> collect_approaches(const RobotSnapshot& robot, const MissionRequest& job,
                                            std::vector<Candidate>& candidates, TimeBudget budget) {
    const auto& steps = job.requirements.steps;
    std::vector<Approaches> approaches;
    approaches.reserve(steps.size());
    for (std::size_t i = 0; i < steps.size(); ++i) {
        if (i != 0) budget.check_periodically(i);
        auto allowed = step_approaches(robot, steps[i], i);
        if (!allowed) return allowed.error();
        approaches.push_back(std::move(*allowed));
    }

    const auto before = candidates.size();
    std::optional<Rejection> denied;
    std::size_t visited = 0;
    for (const auto* first : approaches.front()) {
        budget.check_periodically(++visited);
        if (auto failure = check_cargo(robot, job.requirements, *first, approaches, budget)) {
            if (!denied) denied = std::move(failure);
            continue;
        }
        candidates.push_back({job.mission_id, robot.robot_id, steps.front().target_id, first->node_id});
    }
    if (candidates.size() == before) return denied;
    return {};
}

// Both halves of a visit must be possible with the same station rules and at the same arrival.
MissionRequest combine_visits(const MissionRequest& source) {
    auto job = source;
    auto& steps = job.requirements.steps;
    steps.clear();
    for (const auto& step : source.requirements.steps) {
        if (!step.continues_visit) {
            steps.push_back(step);
            continue;
        }
        auto& visit = steps.back();
        visit.required_actions.insert(visit.required_actions.end(), step.required_actions.begin(), step.required_actions.end());
        visit.load_operations.insert(visit.load_operations.end(), step.load_operations.begin(), step.load_operations.end());
    }
    return job;
}

void consider(const MissionRequest& job, const RobotSnapshot& robot, const Restrictions& excluded,
              CandidateSet& result, TimeBudget budget) {
    auto failure = eligibility(robot, job, excluded);
    if (!failure) failure = collect_approaches(robot, job, result.candidates, budget);
    if (failure) {
        result.exclusions.push_back({job.mission_id, robot.robot_id, failure->reason,
                                     std::move(failure->detail), failure->step_index,
                                     failure->operation_index, std::move(failure->position)});
    }
}

} // namespace

CandidateSet CandidateFilter::prepare(const AssignmentSnapshot& snapshot, TimeBudget budget) const {
    CandidateSet result;
    result.source = snapshot.id;
    const auto excluded = restrictions(snapshot, budget);
    for (const auto& source : snapshot.missions) {
        budget.check();
        std::optional<MissionRequest> combined;
        if (std::ranges::any_of(source.requirements.steps, &MissionStep::continues_visit))
            combined = combine_visits(source);
        const auto& job = combined ? *combined : source;
        if (!job.requested_robot_id) {
            std::size_t checked = 0;
            for (const auto& robot : snapshot.robots) {
                budget.check_periodically(checked++);
                consider(job, robot, excluded, result, budget);
            }
            continue;
        }
        const auto robot = std::ranges::find(snapshot.robots, *job.requested_robot_id, &RobotSnapshot::robot_id);
        if (robot == snapshot.robots.end()) {
            result.exclusions.push_back({job.mission_id, *job.requested_robot_id,
                                         Reason::RequestedRobotMissing, {}, {}});
        } else {
            consider(job, *robot, excluded, result, budget);
        }
    }
    budget.check();
    std::ranges::sort(result.candidates);
    budget.check();
    std::ranges::sort(result.exclusions, {}, [](const auto& item) {
        return std::tie(item.mission_id, item.robot_id);
    });
    return result;
}

} // namespace mission_planning_core::candidates
