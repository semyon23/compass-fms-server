#pragma once

#include "traffic_planning_core/model/Flow.hpp"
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

// Только решения без новых прав. Геометрия и наблюдения уже хранятся в PlanningState.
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
    bool operator==(const BaseDependencies&) const = default;
};

} // namespace traffic_planning_core
