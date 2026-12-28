#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"

namespace traffic_planning_core {

// Результат применения расчёта в Control. Проезд робота подтверждается отдельно.
enum class ApplicationStatus { Discarded, Applied };

struct ExecutionFeedback {
    SnapshotId source;
    ApplicationStatus status{ApplicationStatus::Discarded};
};

} // namespace traffic_planning_core
