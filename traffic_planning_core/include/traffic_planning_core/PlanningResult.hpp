#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Geometry.hpp"
#include "traffic_planning_core/model/Conflicts.hpp"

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
    RouteOutOfRange,
    UnknownProfile,
    UnknownLoad,
    InvalidGeometry,
    MissingHeight,
    InvalidExecution,
    InvalidMotionLimits,
    InvalidReservation,
    UnreconciledExecution,
    InvalidTimeWindow,
    InsufficientData,
    StartBlocked,
    RouteBlocked,
    NoRouteWithinWindow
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
    std::vector<MotionAssessment> motion{};
    std::optional<SnapshotId> based_on{};
    ReservationTable reservations{};
    std::map<std::string, ReservationConflict, std::less<>> blockers{};
    ConflictGraph conflicts{};
};

struct TimedVisit {
    Milliseconds arrival{};
    std::optional<Milliseconds> departure{};
    bool operator==(const TimedVisit&) const = default;
};

struct RouteSchedule {
    std::size_t start_visit{}; // Граница неизменяемой части пути.
    Milliseconds waiting{};
    std::vector<TimedVisit> visits{};
    std::vector<PlannedReservation> reservations{};
    std::vector<ReservationConflict> dependencies{}; // Требуют подтверждённого освобождения.
    ConflictGraph conflicts{}; // Общая область сравнения текущих путей и пробы.
    bool operator==(const RouteSchedule&) const = default;
};

struct RouteEstimate {
    std::optional<std::chrono::milliseconds> travel_time;
    std::vector<std::string> nodes;
    std::vector<std::string> edges;
    double length_m{};
    double penalty_seconds{};
    double cost_seconds{}; // Движение до округления, ожидание и штрафы.
    std::optional<RouteGeometry> geometry{};
    std::optional<RouteSchedule> schedule{};

    bool operator==(const RouteEstimate&) const = default;
};

} // namespace traffic_planning_core
