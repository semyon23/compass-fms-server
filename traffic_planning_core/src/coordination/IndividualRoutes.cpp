#include "coordination/IndividualRoutes.hpp"
#include "coordination/ManeuverDetector.hpp"

#include <algorithm>
#include <set>

namespace traffic_planning_core::coordination {

IndividualRoutes::IndividualRoutes(const PlanningRequest& request, const ReservationTable& live,
                                   std::span<const reservations::Estimate> estimates, std::span<const Job> jobs)
    : request_(request), fixed_(live), estimates_(estimates) {
    // Только изменяемые прогнозы участников поиска конкурируют в PBS. Чужие права остаются в календаре.
    for (const auto& job : jobs) {
        auto& robot = fixed_.robots.at(job.robot.robot_id);
        if (!robot.route || robot.route->pending) continue;
        std::erase_if(robot.planned, [&](const auto& plan) { return plan.space.visit > robot.route->base_end; });
    }
}

std::expected<Route, PlanningError> IndividualRoutes::route(const Job& job, const ReservationTable& table,
                                                           routing::TimedOptions options) const {
    options.rejected_exit = job.rejected_exit;
    auto result = routing::evaluate_timed(request_, job.movement, job.robot, job.profile, table, estimates_, options);
    if (!result) return std::unexpected(result.error());
    return std::make_shared<const RouteEstimate>(std::move(*result));
}

StartRoutes IndividualRoutes::prepare(const Job& job) const {
    StartRoutes start{job};
    const auto& id = job.robot.robot_id;
    const auto& records = fixed_.robots.at(id);
    const routing::TimedOptions fastest{routing::Objective::EarliestArrival};
    // Сначала проверяем весь снимок. Неизвестная позиция исключает даже пробный выезд.
    const auto initial = route(job, fixed_, fastest);
    if (!initial) {
        start.error = initial.error();
        if (start.error == PlanningError::RouteBlocked) explain_obstruction(start);
        return start;
    }
    // Сравниваем от одной фактической границы, включая ограничения карты и груза.
    ReservationTable alone;
    alone.robots.emplace(id, records);
    const auto free = route(job, alone, fastest);
    if (!free) {
        start.error = free.error();
        return start;
    }
    start.free = *free;
    start.initial = *initial;
    const auto& executions = request_.snapshot.executions;
    const auto execution = std::ranges::find_if(executions, [&](const auto& item) { return item.id.robot_id == id; });
    if (execution == executions.end() || execution->base_end == execution->edges.size()) return start;
    const auto suffix = std::span(execution->edges).subspan(execution->base_end);
    start.previous = suffix;
    if (std::ranges::equal(suffix, start.initial->edges)) {
        start.retained = start.initial;
    } else {
        const auto retained = route(job, fixed_, {routing::Objective::EarliestArrival, suffix});
        if (retained) start.retained = *retained;
        else if (retained.error() == PlanningError::SearchLimitReached) start.limited = true;
    }
    return start;
}

void IndividualRoutes::explain_obstruction(StartRoutes& start) const {
    const auto& job = start.job;
    const auto& id = job.robot.robot_id;
    const routing::TimedOptions fastest{routing::Objective::EarliestArrival};
    // Удаление стоящего робота допустимо только в диагностической пробе.
    // Этот путь не попадает в предложение и не открывает проезд.
    ReservationTable alone;
    alone.robots.emplace(id, fixed_.robots.at(id));
    const auto free = route(job, alone, fastest);
    if (!free) return;
    std::set<std::string> checked;
    for (const auto& step : (*free)->schedule->reservations) {
        const auto conflict = fixed_.blocker(id, step.space);
        if (!conflict || conflict->protection != Protection::Occupied ||
            !checked.insert(conflict->owner).second) continue;
        const auto& owner = fixed_.robots.at(conflict->owner);
        if (!owner.occupancy->confirmed || (owner.route && (owner.route->pending ||
            owner.route->base_end != owner.occupancy->space.visit))) continue;
        auto trial = fixed_;
        trial.robots.erase(conflict->owner);
        const auto probe = route(job, trial, fastest);
        if (!probe) continue;
        const auto& path = **probe;
        const auto& spaces = path.schedule->reservations;
        for (std::size_t i = 1; i < spaces.size(); ++i) {
            const auto& space = spaces[i].space;
            if (!reservations::intersects(space, owner.occupancy->space)) continue;
            const bool lane = i % 2 == 1;
            Passage passage{id, space.visit, lane, lane ? path.edges[i / 2] : path.nodes[i / 2]};
            const auto status = owner.occupancy->stationary ? ClearanceStatus::NeedsGoal : ClearanceStatus::NoExit;
            start.clearance = ClearPath{{job.movement.request_id, passage}, conflict->owner, space, status};
            start.free = *probe;
            return;
        }
    }
}

std::expected<Route, PlanningError> IndividualRoutes::replan(
    const StartRoutes& start, const Branch& branch, std::optional<std::span<const std::string>> path) const {
    const auto limits = limits_for(request_.environment.network(), branch, start.job.robot.robot_id, path.has_value());
    const auto exits = departures(start, branch.paths);
    return route(start.job, fixed_, {routing::Objective::EarliestArrival, path, limits, exits});
}

} // namespace traffic_planning_core::coordination
