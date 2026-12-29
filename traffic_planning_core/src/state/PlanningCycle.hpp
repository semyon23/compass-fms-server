#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <expected>

namespace traffic_planning_core::state {

std::expected<void, PlanningError> reconcile(const PlanningRequest& request, PlanningResult& result);
Milliseconds review_time(const PlanningResult& result);
std::expected<PlanningState, PlanningError> apply(const PlanningState& prior, const PlanningResult& result,
                                                 const ExecutionFeedback& feedback);

} // namespace traffic_planning_core::state
