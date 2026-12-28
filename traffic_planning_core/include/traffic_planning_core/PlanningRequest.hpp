#pragma once

#include "traffic_planning_core/PlanningEnvironment.hpp"
#include "traffic_planning_core/PlanningState.hpp"

#include <chrono>
#include <string>
#include <vector>

namespace traffic_planning_core {

struct MovementRequest {
    std::string request_id;
    std::string robot_id;
    std::string goal_id;
};

struct PlanningSnapshot {
    SnapshotId id;
    std::chrono::milliseconds now{};
    std::vector<MovementRequest> movements;
};

// Данные принадлежат вызывающей стороне и должны жить до конца вызова.
struct PlanningRequest {
    const PlanningEnvironment& environment;
    const PlanningSnapshot& snapshot;
    const PlanningState& state;
};

} // namespace traffic_planning_core
