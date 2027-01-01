#pragma once

#include "fleet_dispatch.pb.h"
#include "planning/assignment/Itinerary.hpp"
#include "planning/dispatch/Commands.hpp"

namespace fleet_control::planning::dispatch::route {

[[nodiscard]] std::expected<fms::v1::MoveStep, Issue>
future(const traffic_planning_core::PlanningEnvironment& environment, const assignment::Leg& leg,
       std::optional<double> start_position_tolerance_m);

[[nodiscard]] std::expected<fms::v1::MoveStep, Issue>
build(const traffic_planning_core::PlanningEnvironment& environment, const Command& command);

[[nodiscard]] std::expected<void, Issue>
check_current(const traffic_planning_core::PlanningEnvironment& environment, const Command& command,
              const fms::v1::MoveStep& current);

[[nodiscard]] bool valid_actions(const fms::v1::RouteNode& goal, const mission_planning_core::MissionStep& step);

[[nodiscard]] std::expected<void, Issue>
check_recorded(const traffic_planning_core::PlanningEnvironment& environment,
               const traffic_planning_core::ExecutionState& prior, const fms::v1::MoveStep& current);

// Проверка непрерывности по фактическим узлам, включая ещё не начатые шаги.
[[nodiscard]] bool valid_chain(const traffic_planning_core::PlanningEnvironment& environment,
                               const assignment::Binding& binding, const fms::v1::Mission& mission,
                               std::optional<double> start_position_tolerance_m);
[[nodiscard]] bool allowed_attempt(const fms::v1::MissionNode& step, std::uint32_t attempt);
[[nodiscard]] bool completed(const fms::v1::MoveStep& path, const fms::v1::StepStatus& status);

[[nodiscard]] bool consistent_steps(const fms::v1::Mission& mission, const fms::v1::MissionStatus& status,
                                    std::size_t active);

struct Replacement {
    fms::dispatch::v1::RouteTail tail;
    fms::v1::MoveStep effective;
};

[[nodiscard]] std::expected<Replacement, Issue>
replace(const traffic_planning_core::PlanningEnvironment& environment, const Command& command,
        const fms::v1::MoveStep& current);

} // namespace fleet_control::planning::dispatch::route
