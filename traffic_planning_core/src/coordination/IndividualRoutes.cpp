#include "coordination/IndividualRoutes.hpp"

#include <algorithm>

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

std::expected<Route, PlanningError> IndividualRoutes::replan(
    const StartRoutes& start, const Branch& branch, std::optional<std::span<const std::string>> path) const {
    const auto limits = limits_for(request_.environment.network(), branch, start.job.robot.robot_id);
    return route(start.job, fixed_, {routing::Objective::EarliestArrival, path, limits});
}

} // namespace traffic_planning_core::coordination
