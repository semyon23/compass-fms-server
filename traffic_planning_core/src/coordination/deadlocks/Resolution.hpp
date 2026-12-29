#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <functional>
#include <span>

namespace traffic_planning_core::deadlocks {

struct CheckedStop {
    ReservationSpace occupied;
    double heading_rad;
    Milliseconds arrival;
};

using CheckMoves = std::function<std::optional<CheckedStop>(std::span<const ExecutionState>)>;

void resolve(const PlanningRequest& request, PlanningResult& result, const CheckMoves& check);

} // namespace traffic_planning_core::deadlocks
