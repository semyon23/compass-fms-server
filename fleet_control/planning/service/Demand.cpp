#include "planning/service/Planning.hpp"
#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <cmath>

namespace fleet_control::planning::service {
namespace {
namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;
using Type = mission::MissionType;

bool parked(const traffic::TransportNetwork& graph, const std::string& node) {
    return std::ranges::any_of(graph.stations, [&](const auto& entry) {
        return entry.second.kind == traffic::StationKind::Parking &&
               std::ranges::contains(graph.destinations(entry.first), node);
    });
}

void decide(Input& input, const mission::RobotSnapshot& robot, const Reading& reading,
            snapshots::Milliseconds since) {
    const auto& id = robot.robot_id;
    const auto& policy = input.policy;
    const auto& frame = input.frame;
    const auto& limits = reading.limits;
    const auto allowed = [&](Type type) { return std::ranges::contains(robot.allowed_mission_types, type); };
    if (!reading.percent && (policy.auto_charging || limits.critical_percent)) {
        input.waiting[id] = Reason::MissingPower;
        return;
    }
    const auto critical = limits.critical_percent && reading.percent && *reading.percent <= *limits.critical_percent;
    const auto low = limits.minimum_percent && reading.percent && *reading.percent <= *limits.minimum_percent;
    if (critical || (low && policy.auto_charging)) {
        if (!policy.auto_charging || !allowed(Type::Charging)) input.waiting[id] = Reason::Critical;
        else if (!charge_due(reading.percent, limits)) input.waiting[id] = Reason::MissingLimits;
        else if (!supports(robot, "startCharging", mission::ActionScope::Node) ||
                 !supports(robot, "stopCharging", mission::ActionScope::Instant))
            input.waiting[id] = Reason::NoChargingAction;
        else input.needs.emplace(id, Need{Type::Charging});
        return;
    }
    if (policy.auto_charging && !limits.minimum_percent) {
        input.waiting[id] = Reason::MissingLimits;
        return;
    }
    for (const auto& request : frame.clearances) {
        if (request.blocker != id) continue;
        if (request.status == traffic::ClearanceStatus::NoExit) input.waiting[id] = Reason::NoExit;
        if (request.status == traffic::ClearanceStatus::NeedsGoal && policy.clear_path &&
            allowed(Type::ClearPath) && !request.waiting.request_id.empty()) {
            input.needs.emplace(id, Need{Type::ClearPath, request.waiting.request_id});
            return;
        }
    }
    if (!policy.auto_parking || !allowed(Type::Parking) || low) return;
    if (parked(frame.source->environment->network(), *robot.start_node_id)) {
        input.waiting[id] = Reason::AlreadyParked;
        return;
    }
    const auto now = frame.settings.clock.elapsed;
    if (now - since < policy.idle_timeout) {
        const auto due = since + policy.idle_timeout;
        if (!input.wake_at || due < *input.wake_at) input.wake_at = due;
        input.waiting[id] = Reason::IdleTimer;
        return;
    }
    input.needs.emplace(id, Need{Type::Parking, {}, since});
}
} // namespace

bool charge_due(const std::optional<double>& level, const robot::ChargingLimits& limits) {
    return level && std::isfinite(*level) && *level >= 0. && limits.critical_percent && limits.minimum_percent &&
           limits.maximum_percent && *limits.critical_percent >= 0. &&
           *limits.critical_percent <= *limits.minimum_percent && *limits.minimum_percent < *limits.maximum_percent &&
           *limits.maximum_percent <= 100. && *level <= *limits.minimum_percent;
}

bool supports(const mission::RobotSnapshot& robot, std::string_view action, mission::ActionScope scope) {
    return std::ranges::any_of(robot.capabilities.actions, [&](const auto& item) {
        return item.type == action && item.scope == scope;
    });
}

void IdleTimes::update(Input& input) {
    const auto& frame = input.frame;
    const auto& jobs = frame.source->inputs.assignments;
    auto work = mission::MissionPlanner{}.prepare_candidates(jobs);
    std::set<std::string> working;
    if (work) for (const auto& pair : work->candidates) working.insert(pair.robot_id);

    std::map<std::string, Idle> next;
    for (const auto& robot : jobs.robots) {
        const auto& id = robot.robot_id;
        if (robot.availability != mission::Availability::Ready || !robot.start_node_id) continue;
        if (input.claims.contains(id)) {
            input.waiting[id] = Reason::Reserved;
            continue;
        }
        if (!work || working.contains(id)) {
            input.waiting[id] = Reason::Work;
            continue;
        }
        const auto& reading = frame.readings.at(id);
        const auto previous = idle_.find(id);
        auto since = frame.settings.clock.elapsed;
        if (previous != idle_.end() && previous->second.session == reading.session &&
            previous->second.node == *robot.start_node_id && reading.observed_at >= previous->second.last &&
            reading.observed_at - previous->second.last <= frame.settings.state_timeout)
            since = previous->second.since;
        next.emplace(id, Idle{reading.session, *robot.start_node_id, since, reading.observed_at});
        decide(input, robot, reading, since);
    }
    idle_ = std::move(next);
}

} // namespace fleet_control::planning::service
