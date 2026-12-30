#include "coordination/deadlocks/Dependencies.hpp"
#include "reservations/Resources.hpp"

#include <algorithm>

namespace traffic_planning_core::deadlocks {
namespace {

using Causes = std::map<std::string, WaitDependency>;

void blockers(const PlanningResult& result, const Passage& passage, const ReservationSpace& space, Causes& causes) {
    // Собираем всех владельцев одного препятствия. Первый по ID может не входить в цикл.
    for (const auto& [id, records] : result.reservations.robots) {
        if (id == passage.robot_id || causes.contains(id)) continue;
        if (records.occupancy && reservations::intersects(space, records.occupancy->space)) {
            const auto reason = reservations::spacing_only(space, records.occupancy->space)
                ? WaitReason::Spacing : WaitReason::Occupied;
            causes.emplace(id, WaitDependency{passage, id, records.occupancy->space.visit, reason, space});
            continue;
        }
        for (const auto& claim : records.committed) {
            if (!reservations::intersects(space, claim.space)) continue;
            const auto reason = claim.pending_command ? WaitReason::Pending : WaitReason::Committed;
            causes.emplace(id, WaitDependency{passage, id, claim.space.visit, reason, space});
            break;
        }
    }
}

void section_limits(const PlanningResult& result, const Passage& passage, const ReservationSpace& space,
                    Causes& causes) {
    const auto& limit = result.flow.limits.at(passage.robot_id);
    if (!limit.through || passage.visit != *limit.through + 1) return;
    if (limit.reason == FlowReason::Spacing && limit.blocker) {
        const auto& records = result.reservations.robots.at(*limit.blocker);
        if (records.occupancy) {
            causes.try_emplace(*limit.blocker, WaitDependency{passage, *limit.blocker,
                               records.occupancy->space.visit, WaitReason::Spacing, space});
        }
    }
    if (limit.reason != FlowReason::Capacity && limit.reason != FlowReason::Opposing &&
        limit.reason != FlowReason::Draining) return;
    for (const auto& resource : space.resources) {
        const auto* use = std::get_if<SectionUse>(&resource);
        if (!use) continue;
        const auto& section = result.flow.sections.at(use->index);
        // Остановка перед въездом может быть за несколько рёбер от встречного участка.
        // Попутные на подходе не причина ожидания. Ищем встречные права дальше по пути.
        if (limit.reason == FlowReason::Opposing && section.forward == use->forward) continue;
        for (const auto& id : section.holders) {
            if (id == passage.robot_id || causes.contains(id)) continue;
            const auto& records = result.reservations.robots.at(id);
            if (!records.occupancy) continue;
            causes.emplace(id, WaitDependency{passage, id, records.occupancy->space.visit, WaitReason::Section, space});
        }
    }
}

Causes first_obstacle(const PlanningRequest& request, const PlanningResult& result, const ExecutionState& path) {
    const auto& id = path.id.robot_id;
    const auto& records = result.reservations.robots.at(id);
    const auto& limit = result.flow.limits.at(id);
    Causes causes;
    for (const auto& plan : records.planned) {
        const auto& space = plan.space;
        if (space.visit <= path.base_end) continue;
        if (!causes.empty() && space.visit != causes.begin()->second.waiting.visit) break;
        const bool lane = std::ranges::any_of(space.resources, [](const auto& resource) {
            return std::holds_alternative<LaneUse>(resource);
        });
        const auto& edge = path.edges.at(space.visit - 1);
        const auto& node = request.environment.network().edges.at(edge).edge.to;
        const Passage passage{id, space.visit, lane, lane ? edge : node};
        blockers(result, passage, space, causes);
        if (lane) {
            section_limits(result, passage, space, causes);
        } else if (!limit.through || space.visit > *limit.through) {
            for (const auto& exit : request.snapshot.required_exits) {
                if (exit.robot_id == id || !space.area.overlaps(exit.area, std::max(space.minimum_gap_m, exit.minimum_gap_m))) continue;
                causes.try_emplace(exit.robot_id, WaitDependency{passage, exit.robot_id, exit.visit,
                                                                WaitReason::RequiredExit, space});
            }
        }
    }
    return causes;
}

} // namespace

std::vector<WaitDependency> dependencies(const PlanningRequest& request, const PlanningResult& result) {
    std::map<std::string, Causes> edges;
    for (const auto& path : request.snapshot.executions) {
        edges.emplace(path.id.robot_id, first_obstacle(request, result, path));
    }
    for (const auto& group : result.proposals) {
        for (const auto& item : group.clearances) {
            const auto& passage = item.waiting.passage;
            auto& causes = edges[passage.robot_id];
            if (causes.empty()) blockers(result, passage, item.required, causes);
        }
    }
    std::vector<WaitDependency> waits;
    for (auto& [id, causes] : edges) {
        for (auto& [owner, wait] : causes) waits.push_back(std::move(wait));
    }
    return waits;
}

std::vector<ClearPath> clearance_requests(const PlanningRequest& request, const PlanningResult& result) {
    std::vector<ClearPath> requests;
    const auto& movements = request.snapshot.movements;
    for (const auto& wait : result.waiting.dependencies) {
        if (wait.reason != WaitReason::Occupied && wait.reason != WaitReason::Spacing) continue;
        const auto& owner = result.reservations.robots.at(wait.owner);
        if (owner.unbounded || !owner.occupancy || !owner.occupancy->confirmed || !owner.occupancy->stationary) continue;
        const auto goal = std::ranges::find(movements, wait.owner, &MovementRequest::robot_id);
        if (goal != movements.end()) continue;
        const auto source = std::ranges::find(movements, wait.waiting.robot_id, &MovementRequest::robot_id);
        if (source == movements.end()) continue;
        for (const auto& group : result.proposals) {
            if (group.failure != PlanningError::RouteBlocked ||
                !std::ranges::binary_search(group.members, source->robot_id)) continue;
            requests.push_back({{source->request_id, wait.waiting}, wait.owner, wait.required});
        }
    }
    return requests;
}

} // namespace traffic_planning_core::deadlocks
