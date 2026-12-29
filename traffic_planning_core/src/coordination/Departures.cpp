#include "coordination/IndividualRoutes.hpp"

#include <algorithm>

namespace traffic_planning_core::coordination {
namespace {

bool ready_to_leave(const PlanningSnapshot& snapshot, const std::string& id, const RobotReservations& robot) {
    if (robot.unbounded || !robot.occupancy || !robot.occupancy->confirmed) return false;
    if (!robot.route) return robot.occupancy->stationary.has_value();
    if (robot.route->pending || robot.route->base_end != robot.occupancy->space.visit) return false;
    const auto path = std::ranges::find_if(snapshot.executions, [&](const auto& item) {
        return item.id.robot_id == id;
    });
    if (path == snapshot.executions.end() || path->command_pending || !path->observation) return false;
    const auto& sample = *path->observation;
    return sample.status == MotionStatus::Ready && !sample.edge_id && sample.visit == path->base_end &&
           path->operations.empty();
}

// Срок относится к выходу габарита из исходной области, а не к моменту старта.
std::optional<std::size_t> first_clear_stop(const RobotReservations& robot, const RouteEstimate& path) {
    const auto& occupied = robot.occupancy->space;
    const auto& schedule = *path.schedule;
    if (schedule.start_visit != occupied.visit) return {};
    for (std::size_t i = 1; i < schedule.visits.size(); ++i) {
        const auto& stop = schedule.reservations.at(2 * i).space;
        if (!reservations::intersects(occupied, stop)) return i;
    }
    return {};
}

const PlannedReservation* first_contact(const RouteEstimate& path, const ReservationSpace& occupied) {
    for (const auto& step : path.schedule->reservations) {
        if (reservations::intersects(step.space, occupied)) return &step;
    }
    return nullptr;
}

} // namespace

void IndividualRoutes::find_departures(Starts& starts) const {
    for (auto& [id, start] : starts) {
        if (!start.free) continue;
        if (start.initial && start.initial->schedule->visits.back().arrival <=
                             start.free->schedule->visits.back().arrival) continue;
        // Если перекрыт сам выезд, оставляем цепочку освобождения и наследование приоритета.
        if (!start.initial && (!start.clearance ||
            start.clearance->waiting.passage.visit <= start.free->schedule->start_visit + 1)) continue;
        for (const auto& [other, leader] : starts) {
            if (other == id || !leader.free || leader.free->edges.empty()) continue;
            const auto& robot = fixed_.robots.at(other);
            if (!ready_to_leave(request_.snapshot, other, robot)) continue;
            if (first_contact(*start.free, robot.occupancy->space)) start.leaders.push_back(other);
        }
    }
}

std::vector<reservations::ForecastExit> IndividualRoutes::departures(const StartRoutes& start,
                                                                    const Paths& paths) const {
    std::vector<reservations::ForecastExit> exits;
    for (const auto& id : start.leaders) {
        const auto leader = paths.find(id);
        if (leader == paths.end()) continue;
        const auto& robot = fixed_.robots.at(id);
        if (const auto end = first_clear_stop(robot, *leader->second)) {
            exits.push_back({id, robot.occupancy->space.visit, leader->second->schedule->visits[*end].arrival});
        }
    }
    return exits;
}

std::expected<std::vector<Departure>, std::string> IndividualRoutes::dependencies(
    const Starts& starts, const Paths& paths) const {
    std::vector<Departure> result;
    for (const auto& [id, path] : paths) {
        for (const auto& other : starts.at(id).leaders) {
            const auto& robot = fixed_.robots.at(other);
            const auto* entry = first_contact(*path, robot.occupancy->space);
            if (!entry) continue;
            const auto leader = paths.find(other);
            if (leader == paths.end()) return std::unexpected(id);
            const auto end = first_clear_stop(robot, *leader->second);
            const auto& schedule = *leader->second->schedule;
            if (!end || !entry->interval || entry->interval->begin < schedule.visits[*end].arrival) {
                return std::unexpected(id);
            }
            result.push_back({other, schedule.start_visit + *end, id});
        }
    }
    return result;
}

} // namespace traffic_planning_core::coordination
