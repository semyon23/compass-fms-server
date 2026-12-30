#pragma once

#include "reservations/Protection.hpp"

#include <functional>
#include <string_view>

namespace traffic_planning_core::coordination {

struct Job {
    const MovementRequest& movement;
    const RobotState& robot;
    const GeometryProfile* profile;
    std::string_view rejected_exit{};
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

using RejectedExits = std::map<std::string, std::string>;
RejectedExits rejected_exits(const PlanningRequest& request, const PlanningResult& result);
std::optional<GroupProposal> forward_alternative(
    const PlanningRequest& request, const PlanningResult& result, std::span<const reservations::Estimate> estimates,
    std::span<const Job> jobs, const RejectedExits& exits, GroupProposal& group, const CheckDepartures& check);

} // namespace traffic_planning_core::coordination
