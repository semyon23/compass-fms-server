#pragma once

#include "planning/assignment/Assignment.hpp"
#include "planning/robot/RobotAdapter.hpp"

namespace fleet_control::planning::assignment {

// Только прогноз для заполнения следующих MoveStep. Выданных прав и состояния расчёта здесь нет.
struct Leg {
    std::string origin;
    std::string arrival;
    std::vector<std::string> edges;
    std::vector<double> limits_mps;
};

[[nodiscard]] std::optional<std::vector<Leg>>
forecast_steps(const traffic_planning_core::PlanningEnvironment& environment, const Binding& binding,
               const traffic_planning_core::ExecutionState& first_path, const robot::RobotProfile& profile,
               robot::RobotObservation observation, traffic_planning_core::GroupSearchOptions options);

} // namespace fleet_control::planning::assignment
