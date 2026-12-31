#pragma once

#include "fleet_dispatch.pb.h"
#include "planning/dispatch/Commands.hpp"

namespace fleet_control::planning::dispatch::route {

[[nodiscard]] std::expected<fms::v1::MoveStep, Issue>
build(const traffic_planning_core::PlanningEnvironment& environment, const Command& command);

[[nodiscard]] std::expected<void, Issue>
check_current(const traffic_planning_core::PlanningEnvironment& environment, const Command& command,
              const fms::v1::MoveStep& current);

[[nodiscard]] bool valid_actions(const fms::v1::RouteNode& goal, const mission_planning_core::MissionStep& step);

[[nodiscard]] std::expected<void, Issue>
check_recorded(const traffic_planning_core::PlanningEnvironment& environment,
               const traffic_planning_core::ExecutionState& prior, const fms::v1::MoveStep& current);

struct Replacement {
    fms::dispatch::v1::RouteTail tail;
    fms::v1::MoveStep effective;
};

[[nodiscard]] std::expected<Replacement, Issue>
replace(const traffic_planning_core::PlanningEnvironment& environment, const Command& command,
        const fms::v1::MoveStep& current);

} // namespace fleet_control::planning::dispatch::route
