#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Priority.hpp"
#include "traffic_planning_core/model/BaseDependencies.hpp"
#include "traffic_planning_core/model/Waiting.hpp"
#include "traffic_planning_core/model/Geometry.hpp"
#include "traffic_planning_core/model/Conflicts.hpp"

#include <chrono>
#include <optional>
#include <set>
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
    NoRouteWithinWindow,
    InvalidGroupRequest,
    NoCompatibleSchedule
};

enum class Decision {
    Start, Extend, Keep, Reroute, Wait, Blocked, NoRoute, InsufficientData, SearchLimitReached
};

struct RobotPlan {
    std::string request_id;
    std::string robot_id;
    Decision decision{Decision::Keep};
    std::optional<ExecutionId> execution{}; // Отсутствует у старта с подтверждённой стоянки.
    std::string origin{};
    std::vector<std::string> edges{}; // Включает неизменяемое начало и прогноз после новой границы.
    std::size_t previous_end{};
    std::size_t base_end{};
    FlowReason reason{FlowReason::EndOfRoute};
    std::optional<PlanningError> problem{};
    std::optional<std::string> blocker{};
    std::optional<CycleAction> cycle{};
    std::optional<StopReason> stop{};
    std::vector<ReservationSpace> required{}; // Единый пакет новых прав до base_end включительно.
    std::vector<double> speed_limits_mps{}; // Только новые рёбра, по порядку.
    std::optional<RequiredExit> return_exit{};
    std::optional<double> distance_m{};
    std::optional<Milliseconds> arrival_at{};
    std::optional<Milliseconds> review_at{};
    std::map<std::size_t, std::string> stations{}; // Посещения в защищаемой части, включая исходную стоянку.
    // Ограничения невыданной части для заказа Dispatch. Права на эти рёбра не устанавливаются.
    std::vector<double> horizon_speed_limits_mps{};
    [[nodiscard]] bool covers(const PassageKey& key) const;
    bool operator==(const RobotPlan&) const = default;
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

struct PassageOrder {
    Passage before;
    Passage after;
    auto operator<=>(const PassageOrder&) const = default;
};

struct GroupCost {
    Milliseconds total_loss{};
    Milliseconds worst_loss{};
    Milliseconds waiting{};
    double extra_distance_m{};
    double penalty_seconds{};
    std::size_t changed_routes{};
    bool operator==(const GroupCost&) const = default;
};

struct CoordinatedRoute {
    std::string request_id;
    RouteEstimate route;
    Milliseconds free_travel{};
    Milliseconds loss{};
    bool operator==(const CoordinatedRoute&) const = default;
};

struct RouteAlternative {
    std::vector<std::string> edges;
    double length_m{};
    Milliseconds waiting{};
    bool operator==(const RouteAlternative&) const = default;
};

struct ScheduleAlternative {
    GroupCost cost;
    std::map<std::string, RouteAlternative, std::less<>> routes;
    bool operator==(const ScheduleAlternative&) const = default;
};

struct GroupProposal {
    std::vector<std::string> members; // Включая участников без заявки.
    std::map<std::string, CoordinatedRoute, std::less<>> routes{};
    std::vector<PassageOrder> order{};
    GroupCost cost{};
    std::size_t branches{};
    bool limited{};
    std::optional<PlanningError> failure{};
    std::vector<QueueDecision> queue{};
    std::vector<ClearPath> clearances{};
    std::vector<PriorityTransfer> transfers{};
    std::vector<ScheduleAlternative> alternatives{}; // Другие рассмотренные расписания без прав на движение.
    bool branch_limit_reached{}; // PBS остановлен при наличии ещё не проверенной ветви.

    void mark_branch_limit() {
        limited = true;
        branch_limit_reached = true;
    }

    bool operator==(const GroupProposal&) const = default;
};

struct PlanningResult {
    SnapshotId source;
    std::vector<RobotPlan> plans;
    std::vector<MotionAssessment> motion{};
    std::optional<SnapshotId> based_on{};
    ReservationTable reservations{};
    std::map<std::string, ReservationConflict, std::less<>> blockers{};
    ConflictGraph conflicts{};
    std::vector<GroupProposal> proposals{}; // Проверенные расписания, без команд и новых прав.
    Milliseconds now{};
    FlowReview flow{};
    WaitReport waiting{};
    Milliseconds review_at{};
    std::set<std::string> unreconciled{};
    ConnectionLosses connection_losses{};
    std::optional<BaseDependencies> base_dependencies{};
    std::set<std::string, std::less<>> base_checks{}; // Участники, для которых заново выбирали границу.
};

} // namespace traffic_planning_core
