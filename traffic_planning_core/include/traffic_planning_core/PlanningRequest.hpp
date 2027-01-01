#pragma once

#include "traffic_planning_core/PlanningEnvironment.hpp"
#include "traffic_planning_core/PlanningState.hpp"
#include "traffic_planning_core/model/Motion.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace traffic_planning_core {

struct RoutingWindow {
    Milliseconds latest_arrival{}; // Включительно, по монотонной шкале снимка.
    std::optional<StopContext> idle_surroundings{}; // Для робота без исполняемого пути.
    double idle_position_tolerance_m{}; // Допуск будущего исполнения при старте со стоянки.
    std::optional<double> start_position_tolerance_m{}; // Только первый узел нового заказа.
    std::optional<Milliseconds> waiting_allowance{}; // Суммарное ожидание на всём новом пути.

    // Горизонт каждого варианта равен времени движения по его рёбрам плюс запас ожидания.
    // Оставляем один такт для полуоткрытого интервала резервирования в конце шкалы.
    static RoutingWindow for_route(Milliseconds allowance, std::optional<StopContext> idle = {},
                                   double tolerance_m = 0., std::optional<double> start_tolerance_m = {}) {
        return {Milliseconds::max() - Milliseconds{1}, std::move(idle), tolerance_m, start_tolerance_m, allowance};
    }

    bool valid_at(Milliseconds now) const {
        return now <= latest_arrival && latest_arrival < Milliseconds::max() &&
               (!waiting_allowance || (*waiting_allowance >= Milliseconds::zero() &&
                                       *waiting_allowance < Milliseconds::max()));
    }

    bool operator==(const RoutingWindow&) const = default;
};

struct MovementRequest {
    std::string request_id;
    std::string robot_id;
    std::string goal_id;
    std::optional<RoutingWindow> timing{};
    MissionPriority priority{MissionPriority::Normal};
    std::optional<std::string> arrival_node_id{}; // Закреплённый подъезд к цели, включая станцию.
    bool operator==(const MovementRequest&) const = default;
};

struct RobotState {
    std::string robot_id;
    std::string node_id;
    double max_speed_mps{};
    std::optional<double> load_speed_limit_mps{};
    std::optional<std::string> incoming_edge_id{}; // Обязательно при старте внутри Transit.
    std::optional<GeometryState> geometry{};
    std::optional<StationaryObservation> stationary{}; // Подтверждённая стоянка без исполняемого пути.
    std::uint64_t revision{}; // Версия значимых событий Control, включая отмену и повторное назначение.
    bool operator==(const RobotState&) const = default;
};

enum class Reconciliation { MissingHistory, Verified, Disconnected };

// Событие между расчётами. При потере журнала граница возможного движения неизвестна.
struct Interruption {
    SnapshotId source;
    Milliseconds at;
    std::string robot_id;
    Reconciliation reason{Reconciliation::Disconnected};
};

// Control проверил конкретный ответ на запрос после последнего разрыва и сверил исполнение.
struct ReconnectConfirmation {
    std::uint64_t disconnect_snapshot;
    std::uint64_t observation_sequence;
    bool operator==(const ReconnectConfirmation&) const = default;
};

struct PlanningSnapshot {
    SnapshotId id;
    std::chrono::milliseconds now{};
    std::vector<MovementRequest> movements;
    std::vector<RobotState> robots{};
    std::vector<ExecutionState> executions{};
    std::map<std::string, Polygon, std::less<>> conflict_zones{};
    std::vector<ExecutionId> retired{}; // Control подтвердил прекращение всех прав этого исполнения.
    std::vector<RequiredExit> required_exits{}; // Известные манёвры выезда в этом снимке.
    std::map<std::string, Reconciliation, std::less<>> recovery{}; // События связи и сверки журнала Control.
    double minimum_robot_gap_m{}; // Общий минимум FMS между габаритами с грузом.
    std::map<std::string, ReconnectConfirmation, std::less<>> reconnections{};
};

struct GroupSearchOptions {
    std::size_t max_branches{}; // На компоненту, включая корень и неудачные попытки.
    Milliseconds switch_margin{1000};
    std::optional<std::size_t> max_passes{}; // Предел подтверждённых пропусков готовой заявки.
    bool record_alternatives{}; // Диагностика расписаний. Не влияет на выбор и допуск.
    bool operator==(const GroupSearchOptions&) const = default;
};

struct AdmissionOptions {
    std::optional<std::size_t> max_new_edges{}; // Только реальный лимит передачи, без искусственного горизонта.
    std::optional<BaseHorizon> horizon{}; // Без настроек оборудования оставляем прежний выбор границы.
    BaseReviewMode review_mode{BaseReviewMode::Selective};
    bool operator==(const AdmissionOptions&) const = default;
};

// Данные принадлежат вызывающей стороне и должны жить до конца вызова.
struct PlanningRequest {
    const PlanningEnvironment& environment;
    const PlanningSnapshot& snapshot;
    const PlanningState& state;
    // Общий предел извлечённых для обработки узлов Дейкстры и A*.
    std::optional<std::size_t> max_route_expansions{};
    std::optional<GroupSearchOptions> group_search{};
    std::optional<AdmissionOptions> admission{}; // Без явного запроса возвращаем только оценку.
};

} // namespace traffic_planning_core
