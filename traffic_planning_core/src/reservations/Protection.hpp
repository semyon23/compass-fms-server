#pragma once

#include "motion/MotionAssessment.hpp"

namespace traffic_planning_core::reservations {

struct Estimate {
    MotionAssessment report;
    motion::RemainingPath path{};
};

std::optional<RequiredExit> return_after(const PlanningRequest& request, const ExecutionState& path,
                                         const motion::RemainingPath& geometry, std::size_t start, std::size_t end);

std::expected<ReservationTable, PlanningError> collect(const PlanningRequest& request,
                                                       std::span<const Estimate> estimates);

struct FirstBlocker {
    ReservationConflict conflict;
    std::optional<std::size_t> planned_index;
};

std::optional<FirstBlocker> first_blocker(const ReservationTable& table, const std::string& robot_id);

void update_intervals(RobotReservations& records, const MotionAssessment& report, Milliseconds now);

} // namespace traffic_planning_core::reservations
