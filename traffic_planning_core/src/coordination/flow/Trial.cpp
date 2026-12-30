#include "coordination/flow/Trial.hpp"

namespace traffic_planning_core::flow {

std::optional<Obstacle> Trial::check(const std::string& id, const ReservationSpace& space) const {
    if (const auto conflict = traffic_.live.blocker(id, space)) {
        return Obstacle{conflict->spacing_only ? FlowReason::Spacing : FlowReason::Occupied, conflict->owner};
    }
    for (const auto& other : proposed_) {
        if (other.owner == id || !reservations::intersects(space, other.space)) continue;
        const auto spacing = reservations::spacing_only(space, other.space);
        return Obstacle{spacing ? FlowReason::Spacing : FlowReason::Occupied, other.owner};
    }
    return {};
}

bool Trial::affects_extension(const Participant& robot) const {
    if (proposed_.empty()) return false;
    const auto& planned = robot.records.planned;
    // Первое фактическое препятствие проверено на всём снимке. Пробный пакет
    // может помешать раньше, но не может освободить это место.
    const auto end = robot.report.blocked_space.value_or(planned.size());
    for (std::size_t i = 0; i < end; ++i) {
        const auto& space = planned[i].space;
        if (space.visit <= robot.execution.base_end) continue;
        for (const auto& claim : proposed_) {
            if (claim.owner != robot.execution.id.robot_id && reservations::intersects(space, claim.space)) return true;
        }
    }
    return false;
}

void Trial::include(const Participant& robot, std::size_t through) {
    for (const auto& plan : robot.records.planned) {
        const auto& space = plan.space;
        if (space.visit > robot.execution.base_end && space.visit <= through) {
            proposed_.push_back({robot.execution.id.robot_id, space});
        }
    }
}

} // namespace traffic_planning_core::flow
