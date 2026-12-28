#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Motion.hpp"

#include <map>
#include <optional>

namespace traffic_planning_core {

struct PlanningState {
    std::optional<SnapshotId> last_applied;
    std::map<std::string, MotionObservation, std::less<>> observations{};

    bool operator==(const PlanningState&) const = default;
};

} // namespace traffic_planning_core
