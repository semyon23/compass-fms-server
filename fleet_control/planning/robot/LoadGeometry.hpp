#pragma once

#include "planning/robot/RobotAdapter.hpp"

namespace fleet_control::planning::robot::detail {

bool valid_dimensions(const mission_planning_core::Dimensions& size);
bool valid_reference(const LoadReference& reference);

// Граница для неизвестной загрузки допустима только при полном описании всех вариантов.
std::vector<traffic_planning_core::LoadFootprint> possible_loads(const RobotProfile& profile);

} // namespace fleet_control::planning::robot::detail
