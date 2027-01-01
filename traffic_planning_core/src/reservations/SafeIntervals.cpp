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

bool departure_node(const ReservationSpace& space, const RobotReservations& robot) {
    return space.visit == robot.occupancy->space.visit && std::ranges::any_of(space.resources, [](const auto& use) {
        return std::holds_alternative<NodeUse>(use);
    });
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

std::optional<Milliseconds> Calendar::departure(const std::string& id, const RobotReservations& robot) const {
    if (exits_.empty()) return {};
    const auto exit = std::ranges::find(exits_, id, &ForecastExit::owner);
    if (exit == exits_.end() || exit->time <= now_ || !robot.occupancy || !robot.occupancy->confirmed ||
        robot.occupancy->space.visit != exit->visit) return {};
    if (!robot.route && !robot.occupancy->stationary) return {};
    if (robot.route && (robot.route->pending || robot.route->base_end != exit->visit)) return {};
    return exit->time;
}

Milliseconds Calendar::last_change() const {
    auto last = now_;
    for (const auto& [id, robot] : table_.robots) {
        if (id == robot_) continue;
        for (const auto& plan : robot.planned) {
            if (plan.interval) last = std::max(last, plan.interval->end.value_or(plan.interval->begin));
        }
    }
    for (const auto& limit : limits_) {
        if (limit.leader.interval && limit.leader.interval->end)
            last = std::max(last, *limit.leader.interval->end);
    }
    for (const auto& exit : exits_) last = std::max(last, exit.time);
    return last;
}

Availability Calendar::availability(const ReservationSpace& space) const {
    Availability result;
    std::vector<TimeWindow> blocked;
    for (const auto& limit : limits_) {
        if (space.visit < limit.visit || (space.visit != limit.visit && !limit.subsequent_visits) ||
            std::ranges::find(space.resources, limit.target) == space.resources.end() ||
            !intersects(space, limit.leader.space)) continue;
        const auto end = limit.leader.interval ? limit.leader.interval->end : std::nullopt;
        if (!end || *end > now_) blocked.push_back({now_, end});
    }
    for (const auto& [id, robot] : table_.robots) {
        if (id == robot_) continue;
        if (robot.unbounded) return {};
        const auto leaving = departure(id, robot);
        if (robot.occupancy && intersects(space, robot.occupancy->space)) {
            blocked.push_back({now_, leaving ? leaving : observed_exit(robot)});
            result.dependencies.push_back({id, robot.occupancy->space.visit, space.visit, Protection::Occupied,
                                           spacing_only(space, robot.occupancy->space)});
        }
        for (std::size_t i = 0; i < robot.committed.size(); ++i) {
            const auto& claim = robot.committed[i];
            if (!intersects(space, claim.space)) continue;
            const auto exit = leaving && !claim.pending_command && departure_node(claim.space, robot)
                ? leaving : predicted_exit(robot, i);
            blocked.push_back({now_, exit});
            const auto kind = claim.pending_command ? Protection::Pending : Protection::Committed;
            result.dependencies.push_back({id, claim.space.visit, space.visit, kind, spacing_only(space, claim.space)});
        }
        for (const auto& plan : robot.planned) {
            if (leaving && departure_node(plan.space, robot)) continue;
            if (intersects(space, plan.space)) blocked.push_back(plan.interval.value_or(TimeWindow{now_}));
        }
    }
    result.free = complement(std::move(blocked), now_);
    return result;
}

} // namespace traffic_planning_core::reservations
