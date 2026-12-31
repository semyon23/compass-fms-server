#pragma once

#include "mission_planning_core/MissionPlanner.hpp"
#include "traffic_planning_core/TrafficPlanner.hpp"

#include <expected>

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

    [[nodiscard]] std::expected<traffic_planning_core::PlanningResult, traffic_planning_core::PlanningError>
    assess_traffic(const traffic_planning_core::PlanningEnvironment& environment,
                   const traffic_planning_core::PlanningSnapshot& snapshot,
                   const traffic_planning_core::PlanningState& state,
                   const traffic_planning_core::GroupSearchOptions& search) const;

private:
    mission_planning_core::MissionPlanner missions_;
    traffic_planning_core::TrafficPlanner traffic_;
};

} // namespace fleet_control::planning
