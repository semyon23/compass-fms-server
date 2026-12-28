#include "reservations/SafeIntervals.hpp"
#include "reservations/Resources.hpp"

#include <algorithm>

namespace traffic_planning_core::reservations {
namespace {

// Конечная остановка выданного пути не исчезает по прогнозу продолжения.
// На ней робот вправе остаться, даже если больше не получит ни одной команды.
std::optional<Milliseconds> predicted_exit(const RobotReservations& robot, std::size_t index) {
    const auto& claim = robot.committed[index];
    if (claim.pending_command || !robot.occupancy || !robot.occupancy->confirmed || !robot.route) return {};
    const auto& space = claim.space;
    if (space.visit == robot.route->base_end && std::ranges::any_of(space.resources, [](const auto& use) {
        return std::holds_alternative<NodeUse>(use);
    })) return {};
    if (index >= robot.planned.size()) return {};
    const auto& plan = robot.planned[index];
    if (plan.space != space || !plan.interval) return {};
    return plan.interval->end;
}

std::optional<Milliseconds> observed_exit(const RobotReservations& robot) {
    if (!robot.route || !robot.occupancy->confirmed) return {};
    // Даже при мгновенном выезде из узла хвост может занимать его до следующего наблюдения.
    for (std::size_t i = 0; i < robot.committed.size(); ++i) {
        const auto& space = robot.committed[i].space;
        if (std::ranges::any_of(space.resources, [](const auto& use) {
            return std::holds_alternative<LaneUse>(use);
        })) return predicted_exit(robot, i);
    }
    return {};
}

} // namespace

std::vector<TimeWindow> complement(std::vector<TimeWindow> occupied, Milliseconds now) {
    std::vector<TimeWindow> free;
    std::ranges::sort(occupied, {}, &TimeWindow::begin);
    for (const auto& block : occupied) {
        if (!block.valid()) return {};
        if (block.begin > now) free.push_back({now, block.begin});
        if (!block.end) return free;
        now = std::max(now, *block.end);
    }
    free.push_back({now});
    return free;
}

Availability Calendar::availability(const ReservationSpace& space) const {
    Availability result;
    std::vector<TimeWindow> blocked;
    for (const auto& limit : limits_) {
        if (space.visit != limit.visit ||
            std::ranges::find(space.resources, limit.target) == space.resources.end() ||
            !intersects(space, limit.leader.space)) continue;
        const auto end = limit.leader.interval ? limit.leader.interval->end : std::nullopt;
        if (!end || *end > now_) blocked.push_back({now_, end});
    }
    for (const auto& [id, robot] : table_.robots) {
        if (id == robot_) continue;
        if (robot.unbounded) return {};
        if (robot.occupancy && intersects(space, robot.occupancy->space)) {
            blocked.push_back({now_, observed_exit(robot)});
            result.dependencies.push_back({id, robot.occupancy->space.visit, space.visit, Protection::Occupied});
        }
        for (std::size_t i = 0; i < robot.committed.size(); ++i) {
            const auto& claim = robot.committed[i];
            if (!intersects(space, claim.space)) continue;
            const auto exit = predicted_exit(robot, i);
            blocked.push_back({now_, exit});
            const auto kind = claim.pending_command ? Protection::Pending : Protection::Committed;
            result.dependencies.push_back({id, claim.space.visit, space.visit, kind});
        }
        for (const auto& plan : robot.planned) {
            if (intersects(space, plan.space)) blocked.push_back(plan.interval.value_or(TimeWindow{now_}));
        }
    }
    result.free = complement(std::move(blocked), now_);
    return result;
}

} // namespace traffic_planning_core::reservations
