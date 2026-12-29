#pragma once

#include "reservations/Protection.hpp"

namespace traffic_planning_core::deadlocks {

std::vector<RequiredExit> known_returns(const PlanningRequest& request,
                                        std::span<const reservations::Estimate> estimates,
                                        const ReservationTable& live);

} // namespace traffic_planning_core::deadlocks
