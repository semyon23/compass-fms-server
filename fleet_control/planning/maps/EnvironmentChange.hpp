#pragma once

#include "planning/MapPlanningContext.hpp"

namespace fleet_control::planning::change {

[[nodiscard]] MapResult<> compatible(const traffic_planning_core::PlanningEnvironment& active,
                                     const traffic_planning_core::PlanningEnvironment& candidate,
                                     const traffic_planning_core::PlanningState& prior,
                                     const traffic_planning_core::PlanningSnapshot& snapshot);

[[nodiscard]] MapResult<> check_conflicts(const traffic_planning_core::ReservationTable& table);

[[nodiscard]] MapResult<> verify(const traffic_planning_core::PlanningState& prior,
                                 const traffic_planning_core::PlanningResult& rebuilt);

} // namespace fleet_control::planning::change
