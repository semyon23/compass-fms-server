#include "planning/dispatch/Commands.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace fleet_control::planning::dispatch {
namespace {

namespace traffic = traffic_planning_core;

bool valid_path(const traffic::TransportNetwork& graph, const traffic::RobotPlan& plan,
                const mission_planning_core::Candidate& pair) {
    if (plan.previous_end >= plan.base_end || plan.base_end > plan.edges.size() ||
        plan.edges.size() >= static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
        plan.required.size() != 2 * (plan.base_end - plan.previous_end)) return false;
    auto node = plan.origin;
    for (const auto& id : plan.edges) {
        const auto edge = graph.edges.find(id);
        if (edge == graph.edges.end() || edge->second.edge.from != node) return false;
        node = edge->second.edge.to;
    }
    return node == pair.arrival_node_id && std::ranges::contains(graph.destinations(pair.target_id), node);
}

bool valid_limits(const traffic::RobotPlan& plan) {
    const auto positive = [](double speed) { return std::isfinite(speed) && speed > 0.; };
    return plan.speed_limits_mps.size() == plan.base_end - plan.previous_end &&
           plan.horizon_speed_limits_mps.size() == plan.edges.size() - plan.base_end &&
           std::ranges::all_of(plan.speed_limits_mps, positive) &&
           std::ranges::all_of(plan.horizon_speed_limits_mps, positive);
}

std::expected<traffic::ExecutionState, Issue>
start(const traffic::EnvironmentId& environment, const traffic::RobotPlan& plan,
      const snapshots::RobotFrame& robot, double tolerance) {
    const auto& facts = robot.observation.state.facts;
    if (!std::isfinite(tolerance) || tolerance < 0. || facts.speed_mps.value_or(0.) != 0. ||
        facts.angular_speed.value_or(0.) != 0. || plan.execution || robot.move || plan.previous_end ||
        facts.node_id != plan.origin ||
        !facts.idle || facts.driving || facts.route_pending || facts.next_edge || !facts.mission_id.empty())
        return std::unexpected(Issue::WrongExecution);
    traffic::ExecutionState path;
    // Идентификатор первого MoveStep совпадает с ActiveMission::current_order_id в Dispatch.
    path.id = {environment, plan.robot_id, plan.request_id + "-s0", "s0", 0};
    path.origin = plan.origin;
    path.position_tolerance_m = tolerance;
    path.surroundings.emplace();
    return path;
}

std::expected<traffic::ExecutionState, Issue>
continuation(const traffic::PlanningEnvironment& environment, const traffic::RobotPlan& plan,
             const snapshots::RobotFrame& robot) {
    if (!robot.move || !plan.execution) return std::unexpected(Issue::WrongExecution);
    const auto& previous = *robot.move;
    const auto& path = previous.issued;
    if (path.command_pending || path.pending_extension || path.rejected_extension_id ||
        path.extension_access != traffic::ExtensionAccess::Allowed)
        return std::unexpected(Issue::PendingCommand);
    if (path.id != *plan.execution || path.id.environment != environment.id || !previous.attempt ||
        path.id.robot_id != plan.robot_id || previous.mission_id != plan.request_id ||
        !snapshots::confirms_boundary(environment, robot.observation.state, previous))
        return std::unexpected(Issue::WrongExecution);
    constexpr auto max_revision = std::numeric_limits<std::uint32_t>::max();
    if (path.id.revision >= max_revision || previous.order_update == max_revision)
        return std::unexpected(Issue::RevisionOverflow);
    if (path.origin != plan.origin || path.base_end != plan.previous_end ||
        (!path.issued_speed_limits_mps.empty() && path.issued_speed_limits_mps.size() != path.base_end) ||
        !std::equal(path.edges.begin(), path.edges.begin() + path.base_end, plan.edges.begin()))
        return std::unexpected(Issue::WrongRoute);

    if (plan.decision == traffic::Decision::Extend) {
        if (plan.edges != path.edges) return std::unexpected(Issue::WrongRoute);
    } else {
        if (plan.decision != traffic::Decision::Reroute || plan.edges == path.edges ||
            path.edges.size() == path.base_end ||
            path.station_visits.upper_bound(path.base_end) != path.station_visits.end() ||
            std::ranges::any_of(path.operations, [&](const auto& op) { return op.visit > path.base_end; }))
            return std::unexpected(Issue::WrongRoute);
        if (!previous.waiting_for_release || previous.confirmed_visit != path.base_end ||
            robot.observation.state.facts.idle) return std::unexpected(Issue::WaitingForBoundary);
        const auto old_goal = environment.network().edges.find(path.edges.back());
        if (old_goal == environment.network().edges.end() || old_goal->second.edge.to !=
            environment.network().edges.at(plan.edges.back()).edge.to)
            return std::unexpected(Issue::WrongRoute);
    }
    auto next = path;
    ++next.id.revision;
    next.observation.reset();
    if (plan.decision == traffic::Decision::Reroute && next.surroundings)
        next.surroundings->first_blocked_edge.reset();
    return next;
}

} // namespace

std::expected<Command, Issue>
prepare(const traffic::PlanningEnvironment& environment, const traffic::RobotPlan& plan,
        const assignment::Binding& binding, const snapshots::RobotFrame& robot, double start_tolerance_m) {
    const auto& pair = binding.assignment.candidate;
    const auto& seen = robot.observation.state;
    const auto& steps = binding.mission.requirements.steps;
    if (binding.source.environment != environment.id || plan.robot_id != pair.robot_id ||
        plan.request_id.empty() || plan.request_id != pair.mission_id || plan.request_id != binding.mission.mission_id ||
        steps.empty() || steps.front().target_id != pair.target_id) return std::unexpected(Issue::WrongAssignment);
    if (robot.pending_command) return std::unexpected(Issue::PendingCommand);
    if (seen.stamp.session.dispatch_instance.empty() || seen.robot.motion.robot_id != plan.robot_id ||
        seen.facts.map_id != environment.id.map_id ||
        seen.facts.interrupted || seen.facts.operating || seen.facts.charging)
        return std::unexpected(Issue::WrongExecution);
    if (!valid_path(environment.network(), plan, pair)) return std::unexpected(Issue::WrongRoute);
    if (!valid_limits(plan)) return std::unexpected(Issue::MissingSpeed);

    auto path = plan.decision == traffic::Decision::Start
        ? start(environment.id, plan, robot, start_tolerance_m)
        : continuation(environment, plan, robot);
    if (!path) return std::unexpected(path.error());
    path->edges = plan.edges;
    path->base_end = plan.base_end;
    path->station_visits.insert(plan.stations.begin(), plan.stations.end());
    path->issued_speed_limits_mps.resize(plan.previous_end);
    for (double speed : plan.speed_limits_mps) path->issued_speed_limits_mps.emplace_back(speed);
    const std::uint32_t update = robot.move ? robot.move->order_update + 1 : 0;
    return Command{plan.decision, seen.stamp.session.dispatch_instance, binding, robot.move, std::move(*path),
                   update, plan.horizon_speed_limits_mps};
}

traffic::ExecutionFeedback unissued(const traffic::PlanningResult& result) {
    traffic::ExecutionFeedback feedback{result.source, traffic::ApplicationStatus::Applied};
    if (result.plans.empty()) return feedback;
    auto& commands = feedback.commands.emplace();
    for (const auto& plan : result.plans) {
        if (!plan.required.empty()) commands.emplace(plan.robot_id, traffic::CommandReceipt{});
    }
    return feedback;
}

traffic::CommandReceipt installed(const Reservation& reservation) {
    const auto& command = *reservation.command;
    const auto& path = command.next;
    return {traffic::CommandOutcome::Installed, reservation.command_id, path.id, command.binding.mission.mission_id,
            {path.edges.begin(), path.edges.begin() + path.base_end}};
}

} // namespace fleet_control::planning::dispatch
