#pragma once

#include "traffic_planning_core/model/Motion.hpp"
#include "traffic_planning_core/model/TransportNetwork.hpp"

namespace traffic_planning_core::motion {

enum class Turn { Through, Return, Forbidden };

Turn turn(const TransportNetwork& graph, const std::string* incoming, const NetworkEdge& outgoing);
bool returns_on_lane(const TransportNetwork& graph, const ExecutionState& path, std::size_t end);
bool replace_suffix(ExecutionState& path, const std::vector<std::string>& edges);

} // namespace traffic_planning_core::motion
