#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"
#include "motion/MotionAssessment.hpp"

#include <expected>

namespace traffic_planning_core::routing {

std::expected<motion::RemainingPath, PlanningError> remaining_path(const motion::AssessmentInput& input,
    const motion::Progress& progress, const GeometryProfile* profile);

std::expected<RouteEstimate, PlanningError> evaluate(const TransportNetwork& graph,
                                                     const RobotState& robot,
                                                     const std::string& goal,
                                                     std::optional<std::size_t> max_expansions,
                                                     const GeometryProfile* profile,
                                                     double position_tolerance_m,
                                                     const std::optional<std::string>& arrival_node = {});

} // namespace traffic_planning_core::routing
