#include "coordination/flow/Trial.hpp"

#include <algorithm>

namespace traffic_planning_core::flow {

Trial::Trial(const Traffic& traffic) : traffic_(traffic) {
    for (const auto& [id, records] : traffic.live.robots) {
        if (records.occupancy) {
            const auto& space = records.occupancy->space;
            auto minimum = minimum_gap(space);
            for (const auto& [index, owners] : traffic.review.memory.occupied) {
                if (owners.contains(id)) minimum = std::max(minimum, traffic.definition(index).minimum_gap_m);
            }
            live_.push_back({id, space, minimum});
        }
        for (const auto& reservation : records.committed) {
            live_.push_back({id, reservation.space, minimum_gap(reservation.space)});
        }
    }
}

double Trial::minimum_gap(const ReservationSpace& space) const {
    double minimum = 0.;
    const auto include = [&](std::size_t index) {
        minimum = std::max(minimum, traffic_.definition(index).minimum_gap_m);
    };
    for (const auto& resource : space.resources) {
        if (const auto* use = std::get_if<SectionUse>(&resource)) include(use->index);
        if (const auto* node = std::get_if<NodeUse>(&resource)) {
            const auto merge = traffic_.junctions.find(node->id);
            if (merge != traffic_.junctions.end()) {
                for (const auto index : merge->second) include(index);
            }
        }
    }
    return minimum;
}

bool Trial::too_close(const Claim& a, const Claim& b) const {
    const auto minimum = std::max(a.minimum, b.minimum);
    if (minimum == 0) return false;
    const auto extra = traffic_.additional_gap(minimum, a.owner, b.owner);
    return extra > 0 && a.space.area.with_position_error(extra).overlaps(b.space.area);
}

std::optional<Obstacle> Trial::check(const std::string& id, const ReservationSpace& space) const {
    if (const auto conflict = traffic_.live.blocker(id, space)) return Obstacle{FlowReason::Occupied, conflict->owner};
    const Claim candidate{id, space, minimum_gap(space)};
    for (const auto& other : live_) {
        if (other.owner != id && too_close(candidate, other)) return Obstacle{FlowReason::Spacing, other.owner};
    }
    for (const auto& other : proposed_) {
        if (other.owner == id) continue;
        if (reservations::intersects(space, other.space)) return Obstacle{FlowReason::Occupied, other.owner};
        if (too_close(candidate, other)) return Obstacle{FlowReason::Spacing, other.owner};
    }
    return {};
}

void Trial::include(const Participant& robot, std::size_t through) {
    for (const auto& plan : robot.records.planned) {
        const auto& space = plan.space;
        if (space.visit > robot.execution.base_end && space.visit <= through) {
            proposed_.push_back({robot.execution.id.robot_id, space, minimum_gap(space)});
        }
    }
}

} // namespace traffic_planning_core::flow
