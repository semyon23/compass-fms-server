#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Priority.hpp"

namespace traffic_planning_core {

// Результат применения расчёта в Control. Проезд робота подтверждается отдельно.
enum class ApplicationStatus { Discarded, Applied };

struct ExecutionFeedback {
    SnapshotId source;
    ApplicationStatus status{ApplicationStatus::Discarded};
    std::vector<PassageReceipt> passages{};
    std::vector<PassageKey> finished{}; // Подтверждённое продвижение или отмена заявки на это прохождение.
};

} // namespace traffic_planning_core
