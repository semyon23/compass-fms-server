#pragma once

#include "reservations/Protection.hpp"

namespace traffic_planning_core::coordination {

struct Job {
    const MovementRequest& movement;
    const RobotState& robot;
    const GeometryProfile* profile;
};

std::expected<std::vector<GroupProposal>, PlanningError> coordinate(
    const PlanningRequest& request, const ReservationTable& live,
    std::span<const reservations::Estimate> estimates, std::span<const Job> jobs);

} // namespace traffic_planning_core::coordination
