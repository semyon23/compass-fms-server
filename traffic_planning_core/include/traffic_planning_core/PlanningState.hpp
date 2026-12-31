#pragma once

#include "traffic_planning_core/ExecutionFeedback.hpp"
#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Reservations.hpp"
#include "traffic_planning_core/model/Priority.hpp"
#include "traffic_planning_core/model/BaseDependencies.hpp"

#include <map>
#include <optional>
#include <set>

namespace traffic_planning_core {

struct CommandAttempt {
    CommandFeedback feedback;
    std::optional<ProtectedRoute> previous{};
    std::optional<RequiredExit> added_exit{};
    bool operator==(const CommandAttempt&) const = default;
};

struct CommandHistory {
    ExecutionId execution;
    std::set<std::string> ids;
    std::optional<CommandAttempt> latest{};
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
    ConnectionLosses connection_losses{};
    std::optional<BaseDependencies> base_dependencies{};
    std::optional<Milliseconds> control_review_at{};
    // Номер границы для ещё не выполненного запроса из observations того же исполнения.
    std::map<std::string, std::size_t, std::less<>> requested_base_ends{};

    bool operator==(const PlanningState&) const = default;
};

} // namespace traffic_planning_core
