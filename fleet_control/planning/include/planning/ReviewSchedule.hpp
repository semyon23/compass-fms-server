#pragma once

#include "planning/MapPlanningContext.hpp"

#include <optional>

namespace fleet_control::planning {

enum class PlanningStep { Assess, Replace, Assign };

// Один сигнал запуска на карту. Сами события владелец применяет до объединения сигналов.
class ReviewSchedule {
public:
    using Time = snapshots::Milliseconds;

    ReviewSchedule(Time interval, Time state_timeout);
    void change_interval(Time interval);
    void request();
    [[nodiscard]] std::optional<Time> check(MapPlanningContext& map, Time now);
    [[nodiscard]] bool enqueue_if_ready(const MapPlanningContext& map);
    [[nodiscard]] std::optional<PlanningStep> take(const MapPlanningContext& map);

private:
    enum class Status { Idle, Requested, Queued };

    Time interval_;
    Time state_timeout_;
    std::optional<Time> control_at_;
    Status status_{Status::Idle};
};

} // namespace fleet_control::planning
