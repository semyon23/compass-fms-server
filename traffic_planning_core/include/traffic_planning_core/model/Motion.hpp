#pragma once

#include "traffic_planning_core/model/Geometry.hpp"
#include "traffic_planning_core/model/PlanningIds.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace traffic_planning_core {

struct Node;

using Milliseconds = std::chrono::milliseconds;

struct ExecutionId {
    EnvironmentId environment;
    std::string robot_id;
    std::string order_id;
    std::string step_id;
    std::uint64_t revision{};
    [[nodiscard]] bool same_step(const ExecutionId& other) const {
        return environment == other.environment && robot_id == other.robot_id &&
               order_id == other.order_id && step_id == other.step_id;
    }
    bool operator==(const ExecutionId&) const = default;
};

enum class MotionStatus { Moving, Ready, Operating, Waiting, Interrupted };

struct ConnectionLoss {
    std::uint64_t snapshot{};
    Milliseconds at{};
    bool operator==(const ConnectionLoss&) const = default;
};

using ConnectionLosses = std::map<std::string, ConnectionLoss, std::less<>>;

struct MotionObservation {
    ExecutionId execution;
    std::uint64_t sequence{};
    Milliseconds observed_at{};
    std::size_t visit{}; // Индекс последнего подтверждённого узла, начальный узел имеет индекс 0.
    std::string node_id;
    std::optional<std::string> edge_id{}; // При движении по ребру нужна позиция на его ломаной.
    std::optional<Point> position{};
    std::optional<double> speed_mps{}; // Модуль скорости. Отсутствие не означает остановку.
    MotionStatus status{MotionStatus::Interrupted};
    bool connected{};
    bool localized{};
    bool extension_requested{}; // Запрос из этого наблюдения текущего исполнения.
    std::optional<double> heading_rad{}; // Курс именно этого наблюдения при повторной проверке пути.
    bool operator==(const MotionObservation&) const = default;
};

struct Operation {
    std::string id;
    std::size_t visit{};
    std::optional<Milliseconds> duration{};
    std::optional<Milliseconds> started_at{};
    bool operator==(const Operation&) const = default;
};

struct RequiredExit {
    std::string robot_id;
    std::size_t visit{};
    OccupiedArea area;
    double minimum_gap_m{}; // Требование участка на пути выезда.
    bool operator==(const RequiredExit&) const = default;
};

struct StopContext {
    std::vector<Polygon> no_stop_areas{};
    std::vector<OccupiedArea> required_exits{};
    std::vector<OccupiedArea> occupied{};
    std::optional<std::size_t> first_blocked_edge{}; // Индекс в полном маршруте, начиная с 0.
    bool operator==(const StopContext&) const = default;
};

struct PendingExtension {
    std::string command_id;
    std::size_t end_visit{};
    bool operator==(const PendingExtension&) const = default;
};

// Защита уже выданного пути сохраняется независимо от допуска к его продолжению.
enum class ExtensionAccess { Allowed, ProtectOnly };

struct ExecutionState {
    ExecutionId id;
    std::string origin;
    std::vector<std::string> edges;
    std::size_t base_end{}; // Индекс последнего выданного узла. После него идёт изменяемый путь.
    std::optional<MotionObservation> observation{};
    Milliseconds max_observation_age{};
    std::optional<double> position_tolerance_m{}; // Явный допуск ранее выданного пути, если он задан.
    std::optional<StopContext> surroundings{};
    std::vector<Operation> operations{}; // Только незавершённые операции.
    bool command_pending{};
    // Дополнительные пределы фактически выданной base по индексам рёбер.
    std::vector<std::optional<double>> issued_speed_limits_mps{};
    std::optional<PendingExtension> pending_extension{};
    std::optional<std::string> rejected_extension_id{}; // Подтверждено, что команда не может исполниться.
    std::map<std::size_t, std::string> station_visits{};
    ExtensionAccess extension_access{ExtensionAccess::Allowed};
    std::optional<double> start_position_tolerance_m{}; // Для старых заказов действует допуск исполнения.
    [[nodiscard]] double stop_margin_m() const { return position_tolerance_m.value_or(0.); }
    [[nodiscard]] bool at_node(std::size_t visit, const Node& node, Point position,
                               const GeometryProfile* profile = nullptr, std::optional<double> heading = {}) const;
    bool operator==(const ExecutionState&) const = default;
};

enum class MotionIssue {
    None, MissingObservation, Disconnected, Unlocalized, WrongExecution, StaleObservation,
    InvalidObservation, UncertainPosition, RegressingProgress, OutsideBase, AwaitingReconnection
};

enum class StopReason {
    Candidate, AlreadyIssued, Transit, StopForbidden, InsufficientData,
    ConflictArea, RequiredExit, BlockedPath, Operation, PendingCommand, Interrupted, Junction
};

struct VisitForecast {
    std::size_t visit{};
    std::string node_id;
    double distance_m{};
    std::optional<Milliseconds> arrival_at{};
    std::optional<Milliseconds> departure_at{};
    StopReason stop{StopReason::InsufficientData};
    bool operator==(const VisitForecast&) const = default;
};

struct BaseReview {
    double remaining_m{};
    double next_state_distance_m{}; // Верхняя оценка пути до следующего подтверждения.
    bool threshold_reached{};
    bool requested{};
    bool threshold_ahead{}; // При следующем гарантированном наблюдении остаток уже достигнет порога.
    bool last_chance() const { return remaining_m <= next_state_distance_m; }
    bool due() const { return threshold_reached || requested || last_chance() || threshold_ahead; }
    bool operator==(const BaseReview&) const = default;
};

struct MotionAssessment {
    ExecutionId execution;
    MotionIssue issue{MotionIssue::None};
    std::optional<MotionObservation> accepted{};
    double edge_progress_m{};
    std::optional<double> remaining_m{};
    std::optional<Milliseconds> travel_time{}; // Только движение.
    std::optional<Milliseconds> arrival_at{};
    std::optional<Milliseconds> completion_at{}; // Включает операции в конечном узле.
    std::optional<Milliseconds> review_at{};
    std::vector<VisitForecast> visits{};
    std::optional<std::size_t> furthest_stop{}; // Кандидат, не команда и не резерв.
    bool base_needs_review{true};
    std::optional<BaseReview> base_review{};
    std::optional<std::size_t> blocked_space{}; // Первое препятствие в planned. Ребро и узел могут иметь один visit.
    bool operator==(const MotionAssessment&) const = default;
};

} // namespace traffic_planning_core
