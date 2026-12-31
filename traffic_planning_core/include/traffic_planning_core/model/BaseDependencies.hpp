#pragma once

#include "traffic_planning_core/model/Flow.hpp"
#include "traffic_planning_core/model/Priority.hpp"
#include "traffic_planning_core/model/Reservations.hpp"

namespace traffic_planning_core {

struct BaseHorizon {
    double base_length_m{}; // От подтверждённого положения, включая оставшуюся часть base.
    double base_extension_threshold_m{}; // Проверяем продление при таком остатке и меньше.
    // Время до следующего пригодного наблюдения. Без гарантии на ребре ждём узловой State.
    std::optional<Milliseconds> next_state{};
    bool operator==(const BaseHorizon&) const = default;
};

enum class BaseReviewMode { Selective, Full };

struct SectionAccess {
    std::size_t section{};
    FlowPhase phase{};
    std::optional<bool> forward{};
    bool holds{};
    bool lateral{};
    bool merging{};
    bool full{};
    bool operator==(const SectionAccess&) const = default;
};

// Решение PBS, существенное для продления. Сдвиг всего прогноза по времени сам по себе
// не меняет порядок движения. Добавление или снятие ожидания на любом ребре меняет его.
struct BaseMovement {
    std::string request_id;
    std::string goal_id;
    std::optional<std::string> arrival_node_id;
    MissionPriority priority{MissionPriority::Normal};
    std::optional<std::vector<std::string>> edges{};
    std::vector<std::size_t> waits{};
    bool operator==(const BaseMovement&) const = default;
};

// Только решения без новых прав. Геометрия исходного пути уже хранится в PlanningState.
struct BaseWatch {
    FlowLimit limit;
    std::vector<std::string> edges;
    std::optional<std::string> incoming;
    std::optional<std::size_t> approach_end;
    std::optional<BaseReview> review;
    std::optional<ReservationConflict> obstacle;
    std::optional<std::size_t> blocked_space;
    std::vector<StopReason> stops;
    std::vector<SectionAccess> sections;
    std::optional<Milliseconds> deadline;
    bool ready{};
    std::uint64_t revision{};
    std::optional<BaseMovement> movement{};
    std::optional<FlowLimit> ceiling{};
    std::optional<std::vector<ReservationSpace>> alternative_spaces{};
    bool operator==(const BaseWatch&) const = default;
};

struct BaseDependencies {
    SnapshotId source;
    std::optional<BaseHorizon> horizon;
    std::optional<std::size_t> edge_limit;
    double minimum_gap_m{};
    std::map<std::string, Polygon, std::less<>> conflict_zones;
    std::map<std::string, BaseWatch, std::less<>> holds;
    std::size_t recorded{};
    // При проверке допуска PBS может заменить или дополнить путь после выданной части.
    std::map<std::string, BaseWatch, std::less<>> trial_holds{};
    [[nodiscard]] std::size_t size() const { return holds.size() + trial_holds.size(); }
    bool operator==(const BaseDependencies&) const = default;
};

} // namespace traffic_planning_core
