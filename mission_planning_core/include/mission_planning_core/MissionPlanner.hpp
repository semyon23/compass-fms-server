#pragma once

#include "mission_planning_core/AssignmentResult.hpp"
#include "mission_planning_core/PlanningOptions.hpp"

#include <expected>
#include <span>

namespace mission_planning_core {

enum class PlanningError {
    MissingMapId,
    MissingRobotId,
    DuplicateRobotId,
    InvalidLoadPosition,
    MissingMissionId,
    DuplicateMissionId,
    InvalidRequestedRobotId,
    InvalidTarget,
    InvalidConstraint,
    SnapshotMismatch,
    UnknownCandidate,
    DuplicateEstimate,
    InvalidEstimate,
    SelectionUnavailable
};

class MissionPlanner {
public:
    [[nodiscard]] std::expected<CandidateSet, PlanningError>
    prepare_candidates(const AssignmentSnapshot& snapshot) const;

    [[nodiscard]] std::expected<AssignmentResult, PlanningError>
    assign(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates = {},
           const PlanningOptions& options = {}) const;
};

} // namespace mission_planning_core
