#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"

#include <span>

namespace traffic_planning_core::routing {

std::vector<GeometryState> additional_configurations(const PlanningRequest& request);

void prepare_junctions(TransportNetwork& graph, const GeometryProfiles& profiles,
                       std::span<const GeometryState> observed = {});

} // namespace traffic_planning_core::routing
