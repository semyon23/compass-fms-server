#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

namespace traffic_planning_core::flow {

using Manoeuvres = std::map<std::string, std::size_t>;

FlowReview review(const PlanningRequest& request, const PlanningResult& result,
                  const FlowLimits& ceilings = {}, const Manoeuvres& manoeuvres = {});

} // namespace traffic_planning_core::flow
