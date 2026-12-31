#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace traffic_planning_core {

using DecisionDependencies = std::map<std::string, std::set<std::string>, std::less<>>;

// Снимок и предложения принадлежат одному вызову plan. Подменить часть выданного пакета нельзя.
class DecisionBatch {
public:
    [[nodiscard]] const PlanningResult& result() const & { return result_; }
    const PlanningResult& result() const && = delete;
    [[nodiscard]] const DecisionDependencies& dependencies() const & { return dependencies_; }
    const DecisionDependencies& dependencies() const && = delete;

private:
    friend class TrafficPlanner;
    DecisionBatch(const PlanningRequest& request, PlanningResult result);

    PlanningSnapshot original_;
    PlanningResult result_;
    DecisionDependencies dependencies_;
    std::optional<GroupSearchOptions> search_;
    std::optional<AdmissionOptions> admission_;
    PassageQueue queue_;
    FlowMemory flow_;
    std::vector<RequiredExit> returns_;
};

enum class DecisionIssue {
    ChangedParticipant, ChangedDependency, NewConflict, Expired, Incomplete, AdmissionChanged
};

struct DecisionValidation {
    SnapshotId source;
    SnapshotId checked_on;
    // Расписания сами по себе не дают права на движение. Выдачу проверяем только для исходных команд.
    std::vector<GroupProposal> schedules{};
    std::vector<RobotPlan> grants{};
    std::map<std::string, DecisionIssue, std::less<>> deferred{};
    // Для установки независимых прав после изменения снимка. Содержит только проверенные команды
    // и текущую защиту. Исходный результат с устаревшей занятостью применять нельзя.
    std::shared_ptr<const PlanningResult> checked_result{};
};

} // namespace traffic_planning_core
