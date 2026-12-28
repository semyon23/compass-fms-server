#pragma once

#include "traffic_planning_core/ExecutionFeedback.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <expected>

namespace traffic_planning_core::state {

// Вызывается для копии состояния только после проверки версии снимка.
std::expected<void, PlanningError> update_queue(PassageQueue& queue, const PlanningResult& result,
                                               const ExecutionFeedback& feedback);

} // namespace traffic_planning_core::state
