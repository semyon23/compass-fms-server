#pragma once

#include "traffic_planning_core/PlanningResult.hpp"

#include <functional>
#include <map>
#include <string>
#include <vector>

namespace fleet_control::planning::movement {

// Причина отсутствия заявки. Ошибки самого поиска остаются в GroupProposal.
enum class Hold {
    EnvironmentChanged, InvalidApproach, InvalidWindow, StaleState, Unavailable,
    PendingCommand, PendingLoad, Unreconciled, Stopped, AtApproach, CoveredByBase
};

using Holds = std::map<std::string, Hold, std::less<>>;

struct Review {
    traffic_planning_core::SnapshotId source;
    std::vector<traffic_planning_core::GroupProposal> groups;
    Holds holds;
};

} // namespace fleet_control::planning::movement
