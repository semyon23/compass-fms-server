#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

namespace traffic_planning_core::deadlocks {

std::vector<WaitDependency> dependencies(const PlanningRequest& request, const PlanningResult& result);
std::vector<ClearPath> clearance_requests(const PlanningRequest& request, const PlanningResult& result);

} // namespace traffic_planning_core::deadlocks
