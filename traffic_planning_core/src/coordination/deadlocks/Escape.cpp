#include "coordination/deadlocks/Escape.hpp"
#include "motion/Continuation.hpp"
#include "routing/StaticRouting.hpp"

#include <algorithm>
#include <deque>

namespace traffic_planning_core::deadlocks {
namespace {

bool includes(const WaitCycle& cycle, const std::string& id) {
    return std::ranges::binary_search(cycle.members, id);
}

const std::string& goal_of(const TransportNetwork& graph, const flow::Participant& robot) {
    if (robot.movement) return robot.movement->goal_id;
    return graph.edges.at(robot.execution.edges.back()).edge.to;
}

bool replaceable(const flow::Participant& robot) {
    const auto& path = robot.execution;
    return robot.ready() && !robot.scheduled_wait(path.base_end) && robot.report.accepted->visit == path.base_end &&
           robot.report.accepted->status == MotionStatus::Ready && path.operations.empty() &&
           path.station_visits.upper_bound(path.base_end) == path.station_visits.end();
}

} // namespace

EscapeSearch::EscapeSearch(const flow::Traffic& traffic, const PlanningResult& result, const CheckMoves& check)
    : traffic_(traffic), result_(result), check_(check) {
    for (const auto& group : result.proposals) {
        for (const auto& id : group.members) spent_[id] = group.branches;
    }
}

bool EscapeSearch::clears(const WaitCycle& cycle, const std::string& id, const ReservationSpace& stop) const {
    for (const auto& wait : result_.waiting.dependencies) {
        if (wait.owner != id || !includes(cycle, wait.waiting.robot_id)) continue;
        if (reservations::intersects(wait.required, stop)) return false;
        for (const auto& resource : wait.required.resources) {
            const auto* use = std::get_if<SectionUse>(&resource);
            if (!use) continue;
            if (wait.reason == WaitReason::Section && traffic_.sections.at(use->index).geometry.touches(stop.area)) {
                return false;
            }
            const auto minimum = traffic_.definition(use->index).minimum_gap_m;
            const auto extra = traffic_.additional_gap(minimum, id, wait.waiting.robot_id);
            if (extra > 0 && stop.area.with_position_error(extra).overlaps(wait.required.area)) return false;
        }
    }
    return true;
}

bool EscapeSearch::clears_at(const WaitCycle& cycle, const flow::Participant& robot, std::size_t visit) const {
    const auto& path = robot.execution;
    const auto& request = traffic_.request;
    const reservations::Resources resources(request.environment.network(), request.snapshot);
    for (const auto& plan : robot.records.planned) {
        if (plan.space.visit != visit || !std::ranges::any_of(plan.space.resources, [](const auto& resource) {
            return std::holds_alternative<NodeUse>(resource);
        })) continue;
        auto at_stop = *robot.report.accepted;
        at_stop.visit = visit;
        at_stop.edge_id.reset();
        return clears(cycle, path.id.robot_id, resources.current(path, at_stop, plan.space.area));
    }
    return false;
}

void EscapeSearch::require_clear_exit(const std::vector<std::string>& members, flow::Manoeuvres& exits) const {
    const WaitCycle cycle{members};
    for (const auto& id : members) {
        const auto it = result_.flow.limits.find(id);
        if (it == result_.flow.limits.end() || !it->second.through) continue;
        const auto through = *it->second.through;
        const auto reason = it->second.reason;
        if (reason != FlowReason::TargetDistance && reason != FlowReason::BeforeCrossing &&
            reason != FlowReason::BaseSufficient) continue;
        const auto& robot = traffic_.robots.at(id);
        if (clears_at(cycle, robot, through)) continue;
        for (const auto& visit : robot.report.visits) {
            if (visit.visit <= through || visit.stop != StopReason::Candidate) continue;
            if (!clears_at(cycle, robot, visit.visit)) continue;
            exits.emplace(id, visit.visit);
            break;
        }
    }
}

bool EscapeSearch::can_continue(WaitCycle& cycle) const {
    for (const auto& id : cycle.members) {
        const auto& robot = traffic_.robots.at(id);
        const auto& sample = *robot.report.accepted;
        const auto base = robot.execution.base_end;
        if (!robot.ready() || sample.visit >= base || !clears_at(cycle, robot, base)) continue;
        cycle.action = CycleAction::ContinueBase;
        cycle.robot_id = id;
        return true;
    }
    for (const auto& id : cycle.members) {
        const auto& robot = traffic_.robots.at(id);
        const auto& limit = result_.flow.limits.at(id);
        if (!limit.through || *limit.through <= limit.base_end || !clears_at(cycle, robot, *limit.through)) continue;
        cycle.action = CycleAction::Advance;
        cycle.robot_id = id;
        const auto start = robot.execution.edges.begin();
        cycle.edges.assign(start + limit.base_end, start + *limit.through);
        return true;
    }
    return false;
}

bool EscapeSearch::check_path(WaitCycle& cycle, const flow::Participant& robot, const Path& edges) {
    auto move = robot.execution;
    if (!motion::replace_suffix(move, edges)) return false;
    chosen_.push_back(move);
    const auto stop = check_(chosen_);
    chosen_.pop_back();
    const auto& id = robot.execution.id.robot_id;
    if (!stop || !clears(cycle, id, stop->occupied)) return false;

    const auto& request = traffic_.request;
    const auto& graph = request.environment.network();
    const auto& destination = graph.edges.at(edges.back()).edge.to;
    const auto& goal = goal_of(graph, robot);
    const auto deadline = robot.movement ? robot.movement->timing->latest_arrival : Milliseconds::max();
    if (stop->arrival > deadline) return false;
    const auto targets = graph.destinations(goal);
    if (std::ranges::find(targets, destination) != targets.end()) {
        cycle.action = CycleAction::Detour;
    } else {
        // Карман должен иметь геометрически проходимый путь к прежней цели.
        // Когда он освободится по времени, проверим после фактического манёвра.
        if (!graph.nodes.at(destination).point.rules.through) return false;
        auto state = *std::ranges::find(request.snapshot.robots, id, &RobotState::robot_id);
        state.node_id = destination;
        state.incoming_edge_id = edges.back();
        state.geometry->heading_rad = stop->heading_rad;
        const auto& profile = request.environment.profiles().at(state.geometry->profile_id);
        const auto onward = routing::evaluate(graph, state, goal, request.max_route_expansions, &profile,
                                              robot.execution.position_tolerance_m);
        if (!onward) {
            if (onward.error() == PlanningError::SearchLimitReached) cycle.action = CycleAction::SearchLimitReached;
            return false;
        }
        if (!onward->travel_time || *onward->travel_time > deadline - stop->arrival) return false;
        if (const auto closed = robot.execution.surroundings->first_blocked_edge) {
            const auto& edge = robot.execution.edges.at(*closed);
            if (std::ranges::find(onward->edges, edge) != onward->edges.end()) return false;
        }
        cycle.action = CycleAction::Yield;
    }
    cycle.robot_id = id;
    cycle.edges = edges;
    chosen_.push_back(std::move(move));
    return true;
}

std::size_t EscapeSearch::remaining(const std::vector<std::string>& members) const {
    const auto& options = traffic_.request.group_search;
    if (!options) return 0;
    auto budget = std::min(options->max_branches, traffic_.request.max_route_expansions.value_or(options->max_branches));
    for (const auto& id : members) {
        const auto it = spent_.find(id);
        if (it != spent_.end()) budget = std::min(budget, options->max_branches - it->second);
    }
    return budget;
}

void EscapeSearch::search(WaitCycle& cycle, std::size_t budget) {
    struct Approach {
        std::string id;
        std::string node;
        Path edges;
        std::set<std::string> visited;
    };
    const auto& graph = traffic_.request.environment.network();
    std::deque<Approach> queue;
    auto order = cycle.members;
    std::ranges::stable_sort(order, {}, [&](const auto& id) { return traffic_.robots.at(id).priority(); });
    for (const auto& id : order) {
        const auto& robot = traffic_.robots.at(id);
        if (!replaceable(robot)) continue;
        const auto& node = robot.report.accepted->node_id;
        queue.push_back({id, node, {}, {node}});
        if (!robot.proposal || robot.proposal->edges.empty()) continue;
        if (cycle.attempts == budget) break;
        ++cycle.attempts;
        if (check_path(cycle, robot, robot.proposal->edges)) return;
    }
    while (!queue.empty()) {
        auto current = std::move(queue.front());
        queue.pop_front();
        const auto& robot = traffic_.robots.at(current.id);
        const auto& node = graph.nodes.at(current.node);
        if (!current.edges.empty() && !node.point.rules.through) continue;
        for (const auto index : node.outgoing_transitions) {
            const auto& link = graph.transitions.at(index);
            if (current.visited.contains(link.to)) continue;
            if (cycle.attempts == budget) {
                cycle.action = CycleAction::SearchLimitReached;
                return;
            }
            ++cycle.attempts;
            auto next = current;
            next.node = link.to;
            next.visited.insert(link.to);
            next.edges.insert(next.edges.end(), link.edges.begin(), link.edges.end());
            if (graph.nodes.at(link.to).allows_stop() && check_path(cycle, robot, next.edges)) return;
            queue.push_back(std::move(next));
        }
    }
}

WaitCycle EscapeSearch::resolve(const std::vector<std::string>& members) {
    WaitCycle cycle{members};
    for (const auto& id : members) {
        const auto it = traffic_.robots.find(id);
        if (it == traffic_.robots.end()) return cycle;
        const auto& robot = it->second;
        if (!robot.report.accepted || robot.records.unbounded || !robot.report.stopping_distance_m) {
            cycle.action = CycleAction::InsufficientData;
            return cycle;
        }
        const auto status = robot.report.accepted->status;
        if (robot.pending() || status == MotionStatus::Operating || status == MotionStatus::Waiting ||
            status == MotionStatus::Interrupted) {
            cycle.action = CycleAction::AwaitConfirmation;
            return cycle;
        }
    }
    for (const auto& id : members) {
        const auto& limit = result_.flow.limits.at(id);
        if (limit.through) continue;
        if (limit.reason == FlowReason::InsufficientData) cycle.action = CycleAction::InsufficientData;
        return cycle;
    }
    if (can_continue(cycle)) return cycle;
    for (const auto& group : result_.proposals) {
        if (group.failure == PlanningError::SearchLimitReached &&
            std::ranges::any_of(group.members, [&](const auto& id) { return includes(cycle, id); })) {
            cycle.action = CycleAction::SearchLimitReached;
            return cycle;
        }
    }
    search(cycle, remaining(members));
    for (const auto& group : result_.proposals) {
        if (!std::ranges::any_of(group.members, [&](const auto& id) { return includes(cycle, id); })) continue;
        for (const auto& id : group.members) spent_[id] += cycle.attempts;
    }
    return cycle;
}

} // namespace traffic_planning_core::deadlocks
