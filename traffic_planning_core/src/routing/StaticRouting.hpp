#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <expected>

namespace traffic_planning_core::routing {

std::expected<RouteEstimate, PlanningError> evaluate(const TransportNetwork& graph,
                                                     const RobotState& robot,
                                                     const std::string& goal,
                                                     std::optional<std::size_t> max_expansions,
                                                     const GeometryProfile* profile);

} // namespace traffic_planning_core::routing
