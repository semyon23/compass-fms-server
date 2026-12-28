#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"

#include <optional>

namespace traffic_planning_core {

struct PlanningState {
    std::optional<SnapshotId> last_applied;

    bool operator==(const PlanningState&) const = default;
};

} // namespace traffic_planning_core
