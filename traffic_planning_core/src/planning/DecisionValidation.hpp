#pragma once

#include "traffic_planning_core/DecisionValidation.hpp"

#include <expected>

namespace traffic_planning_core::validation {

DecisionDependencies dependencies_for(const PlanningResult& result, bool admission);

// Используем штатную оценку занятости и совместный допуск, без поиска новых маршрутов.
std::expected<PlanningResult, PlanningError> observe(const PlanningRequest& request);
std::expected<std::vector<RobotPlan>, PlanningError> admit(const PlanningRequest& request,
                                                          const PlanningResult& observed);

} // namespace traffic_planning_core::validation
