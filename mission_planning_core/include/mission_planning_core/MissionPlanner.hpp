#pragma once

#include "mission_planning_core/AssignmentResult.hpp"
#include "mission_planning_core/PlanningOptions.hpp"
#include "mission_planning_core/SlotSnapshot.hpp"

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
    InvalidQueueTime,
    InvalidPriority,
    InvalidProtectionThreshold,
    InvalidConfirmation,
    TimeLimit,
    InvalidSlotType,
    DuplicateSlotId,
    InvalidSlotAccess
};

class MissionPlanner {
public:
    [[nodiscard]] std::expected<CandidateSet, PlanningError>
    prepare_candidates(const AssignmentSnapshot& snapshot, const PlanningOptions& options = {}) const;

    [[nodiscard]] std::expected<AssignmentResult, PlanningError>
    assign(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates = {},
           const PlanningOptions& options = {}, AssignmentCheckpoint checkpoint = {}) const;

    // Для мест Candidate содержит ID заявки, робота, физического места и узла подъезда.
    [[nodiscard]] std::expected<AssignmentResult, PlanningError>
    allocate_slots(const SlotSnapshot& snapshot, std::span<const PairEstimate> estimates = {},
                   const PlanningOptions& options = {}, AssignmentCheckpoint checkpoint = {}) const;

    // Control передаёт исходный снимок и только состоявшиеся назначения. История остаётся в Control.
    [[nodiscard]] std::expected<QueueReview, PlanningError>
    review_confirmed(const AssignmentSnapshot& snapshot, std::span<const PairEstimate> estimates,
                     const ConfirmedAssignments& confirmed) const;
};

} // namespace mission_planning_core
