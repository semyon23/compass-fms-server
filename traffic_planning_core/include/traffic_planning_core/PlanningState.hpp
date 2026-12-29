#pragma once

#include "traffic_planning_core/ExecutionFeedback.hpp"
#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Reservations.hpp"
#include "traffic_planning_core/model/Priority.hpp"
#include "traffic_planning_core/model/Flow.hpp"

#include <map>
#include <optional>
#include <set>

namespace traffic_planning_core {

struct CommandHistory {
    ExecutionId execution;
    std::set<std::string> ids;
    bool operator==(const CommandHistory&) const = default;
};

struct PlanningState {
    std::optional<SnapshotId> last_applied;
    std::map<std::string, MotionObservation, std::less<>> observations{};
    ReservationTable reservations{};
    PassageQueue queue{};
    FlowMemory flow{};
    std::vector<RequiredExit> returns{}; // Сохраняются до сверки положения и прав.
    std::optional<ExecutionFeedback> last_feedback{};
    std::optional<Milliseconds> last_time{};
    std::map<std::string, CommandHistory, std::less<>> commands{};
    std::set<std::string> unreconciled{};

    bool operator==(const PlanningState&) const = default;
};

} // namespace traffic_planning_core
