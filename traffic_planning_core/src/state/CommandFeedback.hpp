#pragma once

#include "traffic_planning_core/PlanningResult.hpp"
#include "traffic_planning_core/PlanningState.hpp"

#include <expected>

namespace traffic_planning_core::state {

std::expected<void, PlanningError> record_commands(PlanningState& next, const PlanningResult& result,
                                                    const ExecutionFeedback& feedback);

std::expected<PlanningState, PlanningError> resolve_command(const PlanningState& prior,
                                                             const CommandFeedback& feedback);

} // namespace traffic_planning_core::state
