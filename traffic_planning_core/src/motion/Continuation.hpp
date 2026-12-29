#pragma once

#include "traffic_planning_core/model/Motion.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"

namespace traffic_planning_core::motion {

bool returns_from_tip(const TransportNetwork& graph, const ExecutionState& path, std::size_t end);
bool replace_suffix(ExecutionState& path, const std::vector<std::string>& edges);

} // namespace traffic_planning_core::motion
