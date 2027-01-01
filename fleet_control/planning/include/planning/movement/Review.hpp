#pragma once

#include "traffic_planning_core/DecisionValidation.hpp"

#include <functional>
#include <map>
#include <memory>
#include <string>

namespace fleet_control::planning::movement {

// Причина отсутствия заявки. Ошибки самого поиска остаются в GroupProposal.
enum class Hold {
    EnvironmentChanged, InvalidApproach, InvalidWindow, StaleState, Unavailable,
    PendingCommand, AwaitingProgress, PendingLoad, Unreconciled, Stopped, AtApproach, CoveredByBase
};

using Holds = std::map<std::string, Hold, std::less<>>;

struct Review {
    std::shared_ptr<const traffic_planning_core::DecisionBatch> decisions;
    Holds holds;

    [[nodiscard]] const traffic_planning_core::PlanningResult& result() const & { return decisions->result(); }
    const traffic_planning_core::PlanningResult& result() const && = delete;
};

} // namespace fleet_control::planning::movement
