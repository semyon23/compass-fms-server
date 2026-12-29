#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

namespace traffic_planning_core::flow {

FlowReview review(const PlanningRequest& request, const PlanningResult& result, const FlowLimits& ceilings = {});

} // namespace traffic_planning_core::flow
