#pragma once

#include "traffic_planning_core/PlanningEnvironment.hpp"
#include "traffic_planning_core/PlanningState.hpp"
#include "traffic_planning_core/model/Motion.hpp"

#include <chrono>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace traffic_planning_core {

struct RoutingWindow {
    Milliseconds latest_arrival{}; // Включительно, по монотонной шкале снимка.
    std::optional<StopContext> idle_surroundings{}; // Для робота без исполняемого пути.
    std::optional<BrakingProfile> idle_braking{}; // Только для расчёта срока продления после старта.
    double idle_position_tolerance_m{}; // Допуск будущего исполнения при старте со стоянки.
};

struct MovementRequest {
    std::string request_id;
    std::string robot_id;
    std::string goal_id;
    std::optional<RoutingWindow> timing{};
    MissionPriority priority{MissionPriority::Normal};
};

struct RobotState {
    std::string robot_id;
    std::string node_id;
    double max_speed_mps{};
    std::optional<double> load_speed_limit_mps{};
    std::optional<std::string> incoming_edge_id{}; // Обязательно при старте внутри Transit.
    std::optional<GeometryState> geometry{};
    std::optional<StationaryObservation> stationary{}; // Подтверждённая стоянка без исполняемого пути.
};

enum class Reconciliation { MissingHistory, Verified };

struct PlanningSnapshot {
    SnapshotId id;
    std::chrono::milliseconds now{};
    std::vector<MovementRequest> movements;
    std::vector<RobotState> robots{};
    std::vector<ExecutionState> executions{};
    std::map<std::string, Polygon, std::less<>> conflict_zones{};
    std::vector<ExecutionId> retired{}; // Control подтвердил прекращение всех прав этого исполнения.
    std::vector<RequiredExit> required_exits{}; // Известные манёвры выезда в этом снимке.
    std::map<std::string, Reconciliation, std::less<>> recovery{}; // Изменения статуса сверки журнала Control.
    double minimum_robot_gap_m{}; // Общий минимум FMS между габаритами с грузом.
};

struct GroupSearchOptions {
    std::size_t max_branches{}; // На компоненту, включая корень и неудачные попытки.
    Milliseconds switch_margin{1000};
    std::optional<std::size_t> max_passes{}; // Предел подтверждённых пропусков готовой заявки.
    bool record_alternatives{}; // Диагностика расписаний. Не влияет на выбор и допуск.
};

struct BaseHorizon {
    double target_m{}; // От подтверждённого положения, включая оставшуюся часть base.
    // Время до следующего пригодного наблюдения. Без гарантии на ребре ждём узловой State.
    std::optional<Milliseconds> next_state{};
};

struct AdmissionOptions {
    std::optional<std::size_t> max_new_edges{}; // Только реальный лимит передачи, без искусственного горизонта.
    std::optional<BaseHorizon> horizon{}; // Без настроек оборудования оставляем прежний выбор границы.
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
