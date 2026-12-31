#include "coordination/Pbs.hpp"
#include "conflicts/ConflictDetector.hpp"
#include "motion/Continuation.hpp"

#include <algorithm>
#include <ranges>

namespace traffic_planning_core::coordination {
namespace {

bool rejected(const RobotPlan& plan) {
    if (!plan.required.empty() || plan.problem || plan.cycle) return false;
    switch (plan.reason) {
    case FlowReason::Opposing:
    case FlowReason::NoStop:
    case FlowReason::RequiredExit:
    case FlowReason::Occupied:
    case FlowReason::Spacing:
    case FlowReason::Draining:
    case FlowReason::Capacity:
        return true;
    default:
        return false;
    }
}

bool has_forward_exit(const TransportNetwork& graph, const RobotPlan& plan, const RobotState& robot,
                      const NetworkEdge& first) {
    const auto* incoming = robot.incoming_edge_id ? &*robot.incoming_edge_id : nullptr;
    if (plan.previous_end) incoming = &plan.edges.at(plan.previous_end - 1);
    if (!incoming) return false;
    // Штатное ожидание за ведущим не отменяет выбранный путь.
    if (motion::turn(graph, incoming, first) != motion::Turn::Return) {
        if (plan.reason != FlowReason::Opposing && plan.reason != FlowReason::NoStop &&
            plan.reason != FlowReason::RequiredExit) return false;
        if (plan.previous_end == plan.edges.size() || plan.edges[plan.previous_end] == first.edge.id) return false;
    }
    const auto& node = graph.nodes.at(first.edge.from);
    return std::ranges::any_of(node.outgoing, [&](const auto& id) {
        return id != first.edge.id && motion::turn(graph, incoming, graph.edges.at(id)) == motion::Turn::Through;
    });
}

bool independent(const PlanningRequest& request, const PlanningResult& result, const GroupProposal& trial) {
    if (trial.members.size() == result.reservations.robots.size()) return true;
    std::vector<conflicts::Alternative> alternatives;
    for (const auto& group : result.proposals) {
        const auto& routes = group.members == trial.members ? trial.routes : group.routes;
        for (const auto& [id, route] : routes) alternatives.push_back({id, route.route.schedule->reservations});
    }
    for (const auto& [id, route] : trial.routes) {
        if (conflicts::first_external_dependency(result.reservations, request.snapshot.now,
                request.snapshot.required_exits, alternatives, id, trial.members)) return false;
    }
    return true;
}

} // namespace

RejectedExits rejected_exits(const PlanningRequest& request, const PlanningResult& result) {
    RejectedExits exits;
    const auto& graph = request.environment.network();
    for (const auto& plan : result.plans) {
        if (!rejected(plan) || plan.request_id.empty()) continue;
        for (const auto& group : result.proposals) {
            const auto route = group.routes.find(plan.robot_id);
            if (route == group.routes.end() || route->second.route.edges.empty()) continue;
            const auto& first = graph.edges.at(route->second.route.edges.front());
            const auto& robot = *std::ranges::find(request.snapshot.robots, plan.robot_id, &RobotState::robot_id);
            if (has_forward_exit(graph, plan, robot, first)) exits.emplace(plan.robot_id, first.edge.id);
            break;
        }
    }
    return exits;
}

std::optional<GroupProposal> forward_alternative(
    const PlanningRequest& request, const PlanningResult& result, std::span<const reservations::Estimate> estimates,
    std::span<const Job> jobs, const RejectedExits& exits, GroupProposal& group, const CheckDepartures& check) {
    std::vector<Job> members;
    for (const auto& job : jobs) {
        if (!std::ranges::binary_search(group.members, job.robot.robot_id)) continue;
        const auto it = exits.find(job.robot.robot_id);
        auto& member = members.emplace_back(job);
        if (it != exits.end()) member.rejected_exit = it->second;
    }
    const IndividualRoutes routes(request, result.reservations, estimates, members);
    Starts starts;
    for (const auto& job : members) starts.emplace(job.robot.robot_id, routes.prepare(job));
    routes.find_departures(starts);
    const PriorityPolicy policy(request, result.reservations, starts, group.members);
    GroupProposal trial{group.members};
    trial.branches = group.branches;
    // Повторная попытка не меняет чужую группу. Проверяем внешние связи всего решения ниже.
    const auto local = [](const auto&, const auto&) -> std::optional<std::string> { return {}; };
    solve(trial, starts, routes, *request.group_search, policy, {local, check});
    group.branches = trial.branches;
    group.limited |= trial.limited;
    group.branch_limit_reached |= trial.branch_limit_reached;
    trial.limited = group.limited;
    trial.branch_limit_reached = group.branch_limit_reached;
    if (trial.failure || !std::ranges::equal(trial.routes | std::views::keys, group.routes | std::views::keys) ||
        !independent(request, result, trial)) return {};
    return trial;
}

} // namespace traffic_planning_core::coordination
