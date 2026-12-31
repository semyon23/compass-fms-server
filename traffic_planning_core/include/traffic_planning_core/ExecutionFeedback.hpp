#pragma once

#include "traffic_planning_core/model/PlanningIds.hpp"
#include "traffic_planning_core/model/Priority.hpp"

namespace traffic_planning_core {

// Результат применения расчёта в Control. Проезд робота подтверждается отдельно.
enum class ApplicationStatus { Discarded, Applied };

enum class CommandOutcome { NotIssued, Installed, Unknown, Accepted, Rejected, CancelledBeforeSend };

struct CommandReceipt {
    CommandOutcome outcome{CommandOutcome::NotIssued};
    std::string command_id{};
    std::optional<ExecutionId> execution{}; // При старте Control назначает фактическое исполнение.
    std::string request_id{};
    std::vector<std::string> issued_edges{}; // Вся base вплоть до предложенной границы, без прогноза.
    bool operator==(const CommandReceipt&) const = default;
};

// Ответ на одну ранее установленную команду. Карта могла пройти следующие циклы.
struct CommandFeedback {
    SnapshotId installed_on;
    CommandReceipt receipt;
    bool operator==(const CommandFeedback&) const = default;
};

using CommandBatch = std::map<std::string, CommandReceipt, std::less<>>;

struct ExecutionFeedback {
    SnapshotId source;
    ApplicationStatus status{ApplicationStatus::Discarded};
    std::vector<PassageReceipt> passages{};
    std::vector<PassageKey> finished{}; // Подтверждённое продвижение или отмена заявки на это прохождение.
    std::optional<CommandBatch> commands{}; // Явный исход для каждого Start, Extend, Reroute по ID робота.
    bool operator==(const ExecutionFeedback&) const = default;
};

} // namespace traffic_planning_core
