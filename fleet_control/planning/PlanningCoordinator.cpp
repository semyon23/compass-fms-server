#include "planning/PlanningCoordinator.hpp"
#include "planning/MapPlanningContext.hpp"

#include <optional>
#include <utility>

namespace fleet_control::planning {
namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;

std::expected<CandidateBatch, mission::PlanningError>
PlanningCoordinator::prepare_candidates(const mission::AssignmentSnapshot& assignments,
                                        const traffic::SnapshotId& traffic_source,
                                        const mission::PlanningOptions& options) const {
    const auto& environment = traffic_source.environment;
    const mission::SnapshotId source{environment.map_id, environment.map_version, traffic_source.sequence};
    if (assignments.id != source) return std::unexpected(mission::PlanningError::SnapshotMismatch);

    auto selection = missions_.prepare_candidates(assignments, options);
    if (!selection) return std::unexpected(selection.error());
    return CandidateBatch{traffic_source, std::move(*selection)};
}

std::expected<traffic::PlanningResult, traffic::PlanningError>
PlanningCoordinator::assess_traffic(const traffic::PlanningEnvironment& environment,
                                    const traffic::PlanningSnapshot& snapshot,
                                    const traffic::PlanningState& state,
                                    const traffic::GroupSearchOptions& search) const {
    // Допуск к выдаче base запрашивается отдельно от оценки обстановки.
    return traffic_.plan({.environment = environment, .snapshot = snapshot, .state = state,
                          .group_search = search, .admission = std::nullopt});
}

namespace {

traffic::PlanningRequest movement_request(const MapCalculation& work, const traffic::GroupSearchOptions& search) {
    return {.environment = *work.environment, .snapshot = work.inputs.traffic, .state = *work.prior,
            .group_search = search, .admission = work.admission};
}

} // namespace

std::expected<std::shared_ptr<const traffic::DecisionBatch>, traffic::PlanningError>
PlanningCoordinator::plan_decisions(const MapCalculation& work, const traffic::GroupSearchOptions& search) const {
    return traffic_.plan_decisions(movement_request(work, search));
}

std::expected<traffic::DecisionValidation, traffic::PlanningError>
PlanningCoordinator::validate_decision(const traffic::DecisionBatch& batch, const MapCalculation& work,
                                       const traffic::GroupSearchOptions& search) const {
    return traffic_.validate_decision(batch, movement_request(work, search));
}

} // namespace fleet_control::planning
