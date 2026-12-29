#pragma once

#include "traffic_planning_core/model/Waiting.hpp"

#include <span>

namespace traffic_planning_core::deadlocks {

using Component = std::vector<std::string>;

std::vector<Component> cycles(std::span<const WaitDependency> waits);

} // namespace traffic_planning_core::deadlocks
