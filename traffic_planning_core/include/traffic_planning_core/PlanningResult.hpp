#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace traffic_planning_core {

enum class PlanningError {
    MissingMapId,
    EnvironmentMismatch,
    StaleSnapshot,
    FeedbackMismatch,
    RoutingUnavailable,
    UnknownRobot,
    DuplicateRobot,
    UnknownStart,
    InvalidArrival,
    InvalidSpeedLimit,
    UnknownGoal,
    DestinationForbidden,
    NoRoute,
    SearchLimitReached,
    RouteOutOfRange
};

enum class Decision {
    Start, Extend, Keep, Reroute, Wait, Blocked, NoRoute, InsufficientData, SearchLimitReached
};

struct RobotPlan {
    std::string request_id;
    std::string robot_id;
    Decision decision{Decision::Keep};
};

struct PlanningResult {
    SnapshotId source;
    std::vector<RobotPlan> plans;
};

struct RouteEstimate {
    std::optional<std::chrono::milliseconds> travel_time;
    std::vector<std::string> nodes;
    std::vector<std::string> edges;
    double length_m{};
    double penalty_seconds{};
    double cost_seconds{}; // Время до округления плюс штрафы.

    bool operator==(const RouteEstimate&) const = default;
};

} // namespace traffic_planning_core
