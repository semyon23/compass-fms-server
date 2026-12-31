#pragma once

#include "fleet_dispatch.pb.h"
#include "planning/dispatch/Commands.hpp"

namespace fleet_control::planning::dispatch::route {

[[nodiscard]] std::expected<fms::v1::MoveStep, Issue>
build(const traffic_planning_core::PlanningEnvironment& environment, const Command& command);

[[nodiscard]] std::expected<void, Issue>
check_current(const traffic_planning_core::PlanningEnvironment& environment, const Command& command,
              const fms::v1::MoveStep& current);

struct Replacement {
    fms::dispatch::v1::RouteTail tail;
    fms::v1::MoveStep effective;
};

[[nodiscard]] std::expected<Replacement, Issue>
replace(const traffic_planning_core::PlanningEnvironment& environment, const Command& command,
        const fms::v1::MoveStep& current);

} // namespace fleet_control::planning::dispatch::route
