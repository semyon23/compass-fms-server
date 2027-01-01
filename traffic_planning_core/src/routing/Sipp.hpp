#pragma once

#include "routing/RouteSearch.hpp"
#include "reservations/Protection.hpp"
#include "reservations/Resources.hpp"
#include "reservations/SafeIntervals.hpp"

namespace traffic_planning_core::routing {

struct TimedStart {
    std::string node;
    Pose pose;
    std::optional<std::string> incoming;
    std::size_t visit{};
    Milliseconds time{};
    const StopContext& context;
    const OccupiedArea& area; // Фактическая занятость либо уже проверенный конец выданной base.
    double position_tolerance_m{};
    std::optional<std::string> closed_edge{};
};

struct TimedOptions {
    Objective objective{Objective::MapCost};
    std::optional<std::span<const std::string>> fixed_path{};
    std::span<const reservations::PassageLimit> limits{};
    std::span<const reservations::ForecastExit> exits{};
    std::string_view rejected_exit{};
    const Distances* bounds{}; // Для одной заранее проверенной цели и скорости.
    std::function<bool()> expired{};
};

struct TimedSearch {
    const SearchSpace& space;
    const reservations::Resources& resources;
    const reservations::Calendar& calendar;
    const TimedStart& start;
    const std::string& goal;
    Milliseconds deadline;
    motion::ExitConstraints exits{};
    TimedOptions options{};
    std::optional<Milliseconds> waiting_allowance{};
};

std::expected<RouteEstimate, PlanningError> sipp(const TimedSearch& search, SearchBudget& budget);

std::expected<RouteEstimate, PlanningError> evaluate_timed(const PlanningRequest& request,
    const MovementRequest& candidate, const RobotState& robot, const GeometryProfile* profile,
    const ReservationTable& table, std::span<const reservations::Estimate> estimates, TimedOptions options = {});

} // namespace traffic_planning_core::routing
