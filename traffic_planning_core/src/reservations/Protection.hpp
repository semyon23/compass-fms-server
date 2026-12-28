#pragma once

#include "motion/MotionAssessment.hpp"

namespace traffic_planning_core::reservations {

struct Estimate {
    MotionAssessment report;
    motion::RemainingPath path{};
};

std::expected<ReservationTable, PlanningError> collect(const PlanningRequest& request,
                                                       std::span<const Estimate> estimates);

std::optional<ReservationConflict> first_blocker(const ReservationTable& table, const std::string& robot_id);

void update_intervals(RobotReservations& records, const MotionAssessment& report, Milliseconds now);

} // namespace traffic_planning_core::reservations
