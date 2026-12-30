#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <expected>

namespace traffic_planning_core::state {

MotionIssue check_reconnection(const PlanningRequest& request, const MotionObservation& sample);
bool confirmed_parking(const PlanningRequest& request, const std::string& id, const StationaryObservation& sample);
std::expected<void, PlanningError> reconcile(const PlanningRequest& request, PlanningResult& result);

} // namespace traffic_planning_core::state
