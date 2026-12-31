#pragma once

#include "planning/assignment/Assignment.hpp"
#include "traffic_planning_core/TrafficPlanner.hpp"

#include <expected>
#include <memory>

namespace fleet_control::planning {

struct CandidateBatch {
    // У снимка миссий нет ревизии профилей и ограничений среды.
    traffic_planning_core::SnapshotId traffic_source;
    mission_planning_core::CandidateSet selection;
};

class PlanningCoordinator {
public:
    [[nodiscard]] std::expected<CandidateBatch, mission_planning_core::PlanningError>
    prepare_candidates(const mission_planning_core::AssignmentSnapshot& assignments,
                       const traffic_planning_core::SnapshotId& traffic_source,
                       const mission_planning_core::PlanningOptions& options) const;

    [[nodiscard]] assignment::Review
    assign(assignment::Work work, assignment::Clock now = std::chrono::steady_clock::now) const;

    [[nodiscard]] std::expected<traffic_planning_core::PlanningResult, traffic_planning_core::PlanningError>
    assess_traffic(const traffic_planning_core::PlanningEnvironment& environment,
                   const traffic_planning_core::PlanningSnapshot& snapshot,
                   const traffic_planning_core::PlanningState& state,
                   const traffic_planning_core::GroupSearchOptions& search) const;

    [[nodiscard]] std::expected<std::shared_ptr<const traffic_planning_core::DecisionBatch>,
                                traffic_planning_core::PlanningError>
    plan_decisions(const MapCalculation& work, const traffic_planning_core::GroupSearchOptions& search) const;

    [[nodiscard]] std::expected<traffic_planning_core::DecisionValidation, traffic_planning_core::PlanningError>
    validate_decision(const traffic_planning_core::DecisionBatch& batch, const MapCalculation& work,
                      const traffic_planning_core::GroupSearchOptions& search) const;

private:
    mission_planning_core::MissionPlanner missions_;
    traffic_planning_core::TrafficPlanner traffic_;
};

} // namespace fleet_control::planning
