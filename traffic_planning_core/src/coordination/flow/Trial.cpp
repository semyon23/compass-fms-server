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

void Trial::include(const Participant& robot, std::size_t through) {
    for (const auto& plan : robot.records.planned) {
        const auto& space = plan.space;
        if (space.visit > robot.execution.base_end && space.visit <= through) {
            proposed_.push_back({robot.execution.id.robot_id, space});
        }
    }
}

} // namespace traffic_planning_core::flow
