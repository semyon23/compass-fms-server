#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <utility>
#include <variant>

namespace fleet_control::planning {

std::optional<movement::Parts> movement::split(std::span<const std::string> nodes,
                                                std::span<const std::string> edges,
                                                std::size_t visit, std::size_t base_end,
                                                std::string_view confirmed_node) {
    if (nodes.empty() || edges.size() != nodes.size() - 1 || base_end >= nodes.size() || visit > base_end ||
        (!confirmed_node.empty() && nodes[visit] != confirmed_node)) return {};

    Parts result;
    result.released.nodes.assign(nodes.begin() + visit, nodes.begin() + base_end + 1);
    result.released.edges.assign(edges.begin() + visit, edges.begin() + base_end);
    if (base_end < edges.size()) {
        result.planned.nodes.assign(nodes.begin() + base_end, nodes.end());
        result.planned.edges.assign(edges.begin() + base_end, edges.end());
    }
    return result;
}

namespace {

namespace traffic = traffic_planning_core;

std::optional<movement::Parts> remaining(const traffic::TransportNetwork& network,
                                         const traffic::ExecutionState& path, std::size_t visit,
                                         std::size_t end, std::string_view node) {
    std::vector<std::string> nodes{path.origin};
    nodes.reserve(path.edges.size() + 1);
    for (const auto& id : path.edges) {
        const auto edge = network.edges.find(id);
        if (edge == network.edges.end() || edge->second.edge.from != nodes.back()) return {};
        nodes.push_back(edge->second.edge.to);
    }
    return movement::split(nodes, path.edges, visit, end, node);
}

std::optional<movement::Parts> forecast(const movement::Review& review, const std::string& robot,
                                        const std::string& mission) {
    for (const auto& group : review.result().proposals) {
        if (group.failure) continue;
        const auto found = group.routes.find(robot);
        if (found == group.routes.end() || found->second.request_id != mission) continue;
        const auto& plan = found->second.route;
        return movement::split(plan.nodes, plan.edges, 0, 0, {});
    }
    return {};
}

bool confirmed_stop(const traffic::PlanningResult& result, const std::string& id) {
    const auto record = result.reservations.robots.find(id);
    if (record == result.reservations.robots.end() || record->second.unbounded) return false;
    const auto& occupancy = record->second.occupancy;
    return occupancy && occupancy->confirmed && occupancy->stationary.has_value();
}

bool in_cycle(const traffic::WaitReport& waits, const std::string& robot) {
    return std::ranges::any_of(waits.cycles, [&](const auto& cycle) {
        return std::ranges::contains(cycle.members, robot);
    });
}

} // namespace

void MapPlanningContext::collect_waits(const movement::Review& review, movement::Status& status) const {
    const auto& result = review.result();
    for (const auto& wait : result.waiting.dependencies) {
        const auto& id = wait.waiting.robot_id;
        const auto* job = binding(id);
        const auto* own = observation(id);
        if (!job || !own || review.holds.contains(id)) continue;
        const auto& move = robots_.at(id).move;
        // Зависимость дальше по пути ещё не означает, что робот стоит у границы.
        if (own->state.facts.driving || own->state.facts.next_edge ||
            (move && move->confirmed_visit < move->issued.base_end)) continue;
        const auto* other = observation(wait.owner);
        const bool idle = other && confirmed_stop(result, wait.owner) && other->state.facts.idle &&
                          other->state.facts.mission_id.empty() && !binding(wait.owner) &&
                          !queue_.busy_robots.contains(wait.owner);
        status.blocked.push_back({job->mission.mission_id, id, own->state.facts.node_id,
                                  wait.owner, wait.reason, in_cycle(result.waiting, id), idle});
    }
}

movement::Status MapPlanningContext::movement_status() const {
    movement::Status status;
    status.map_id = environment_->id.map_id;
    const auto review = inputs_available_ ? movement_review() : nullptr;
    if (review) {
        status.source = review->result().source;
        status.at = review->result().now;
        collect_waits(*review, status);
    }

    for (const auto& [id, robot] : robots_) {
        if (!robot.binding || recovering(id)) continue;
        const auto& job = robot.binding->mission;
        std::optional<movement::Parts> parts;
        movement::Route route;
        if (robot.move) {
            // До подтверждения нового заказа оставляем прежнюю границу и прежний хвост.
            const auto& move = *robot.move;
            if (move.issued.id.environment != environment_->id || move.mission_id != job.mission_id) continue;
            parts = remaining(environment_->network(), move.issued, move.confirmed_visit,
                              move.issued.base_end, move.confirmed_node);
            if (review && !robot.pending && !robot.expired && robot.verified && !robot.state_ahead() &&
                robot.settled && robot.settled->accepted() && !robot.settled->awaiting_progress &&
                snapshots::confirms_boundary(*environment_, robot.history.latest()->state, move)) {
                const auto& reply = std::get<dispatch::RobotReply>(robot.settled->report);
                route.progress_source = reply.source == dispatch::RobotReply::Source::ScopedRead
                    ? "scoped_read" : "mission_stream";
            }
        } else if (robot.pending) {
            const auto& path = robot.pending->ticket->command->next;
            parts = remaining(environment_->network(), path, 0, 0, path.origin);
        } else if (review && !review->holds.contains(id)) {
            parts = forecast(*review, id, job.mission_id);
        }
        if (!parts) continue;
        route.robot_id = id;
        route.map_id = status.map_id;
        route.map_version = environment_->id.map_version;
        route.mission_id = job.mission_id;
        if (!std::in_range<int>(robot.binding->step.index)) continue;
        route.step_index = static_cast<int>(robot.binding->visit_index());
        for (const auto& step : job.requirements.steps)
            if (!step.continues_visit) route.goals.push_back(step.target_id);
        route.nodes = std::move(parts->released.nodes);
        route.edges = std::move(parts->released.edges);
        route.planned_nodes = std::move(parts->planned.nodes);
        route.planned_edges = std::move(parts->planned.edges);
        status.routes.push_back(std::move(route));
    }
    return status;
}

} // namespace fleet_control::planning
