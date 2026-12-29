#pragma once

#include "reservations/Protection.hpp"

#include <functional>

namespace traffic_planning_core::coordination {

struct Job {
    const MovementRequest& movement;
    const RobotState& robot;
    const GeometryProfile* profile;
};

struct Departure {
    std::string leader;
    std::size_t through;
    std::string follower;
};

using CheckDepartures = std::function<bool(const GroupProposal&, std::span<const Departure>)>;

std::expected<std::vector<GroupProposal>, PlanningError> coordinate(
    const PlanningRequest& request, const ReservationTable& live,
    std::span<const reservations::Estimate> estimates, std::span<const Job> jobs,
    const CheckDepartures& check);

} // namespace traffic_planning_core::coordination
