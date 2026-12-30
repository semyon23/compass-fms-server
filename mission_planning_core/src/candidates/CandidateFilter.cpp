#include "CandidateFilter.hpp"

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

bool includes_all(const std::vector<std::string>& available, const std::vector<std::string>& required) {
    return std::ranges::all_of(required, [&](const auto& item) {
        return std::ranges::contains(available, item);
    });
}

std::optional<Rejection> eligibility(const RobotSnapshot& robot, const MissionRequest& job,
                                     const Restrictions& excluded) {
    const auto unavailable = [&](Reason reason) {
        return Rejection{reason, {}, robot.unavailability_reason};
    };
    switch (robot.availability) {
        case Availability::Unknown: return unavailable(Reason::UnknownAvailability);
        case Availability::Busy: return unavailable(Reason::Busy);
        case Availability::Charging: return unavailable(Reason::Charging);
        case Availability::Unavailable: return unavailable(Reason::Unavailable);
        case Availability::Ready: break;
        default: return unavailable(Reason::UnknownAvailability);
    }
    if (!robot.start_node_id || robot.start_node_id->empty()) return Rejection{Reason::MissingStart};
    if (!std::ranges::contains(robot.allowed_mission_types, job.type))
        return unavailable(Reason::MissionTypeNotAllowed);
    if (const auto it = excluded.find({job.mission_id, robot.robot_id}); it != excluded.end())
        return Rejection{Reason::PairRestricted, {}, std::string(it->second)};
    for (const auto& required : job.requirements.required_equipment)
        if (!std::ranges::contains(robot.capabilities.equipment, required))
            return Rejection{Reason::MissingEquipment, {}, required};
    return {};
}

bool supports(const RobotCapabilities& robot, const ActionSignature& action) {
    return std::ranges::any_of(robot.actions, [&](const auto& offered) {
        return offered.type == action.type && offered.scope == action.scope &&
               includes_all(offered.parameter_keys, action.parameter_keys);
    });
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

std::optional<Reason> station_denial(const RobotSnapshot& robot, const StationRequirements& station,
                                     const std::vector<ActionSignature>& actions) {
    const auto& capabilities = robot.capabilities;
    if (station.allowed_robot_ids && !std::ranges::contains(*station.allowed_robot_ids, robot.robot_id))
        return Reason::StationAccess;
    if (!station.allowed_robot_classes.empty() &&
        !std::ranges::contains(station.allowed_robot_classes, capabilities.robot_class))
        return Reason::StationAccess;
    if (!includes_all(capabilities.equipment, station.required_equipment))
        return Reason::MissingEquipment;
    if (!station.allowed_actions.empty()) {
        for (const auto& action : actions)
            if (!std::ranges::contains(station.allowed_actions, action.type)) return Reason::StationAction;
    }
    if (station.transfer_method || station.transfer_side) {
        const auto compatible = [&](const TransferInterface& device) {
            return (!station.transfer_method || device.method == *station.transfer_method) &&
                   (!station.transfer_side || device.side == *station.transfer_side);
        };
        if (!std::ranges::any_of(capabilities.transfers, compatible)) return Reason::TransferInterfaceMismatch;
    }
    return {};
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

void consider(const MissionRequest& job, const RobotSnapshot& robot, const Restrictions& excluded,
              CandidateSet& result, TimeBudget budget) {
    auto failure = eligibility(robot, job, excluded);
    if (!failure) failure = collect_approaches(robot, job, result.candidates, budget);
    if (failure) {
        result.exclusions.push_back({job.mission_id, robot.robot_id, failure->reason,
                                     std::move(failure->detail), failure->step_index});
    }
}

} // namespace

CandidateSet CandidateFilter::prepare(const AssignmentSnapshot& snapshot, TimeBudget budget) const {
    CandidateSet result;
    result.source = snapshot.id;
    const auto excluded = restrictions(snapshot, budget);
    for (const auto& job : snapshot.missions) {
        budget.check();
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
