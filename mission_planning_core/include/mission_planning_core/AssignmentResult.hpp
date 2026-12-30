#pragma once

#include "mission_planning_core/PairEstimate.hpp"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace mission_planning_core {

enum class ExclusionReason {
    RequestedRobotMissing,
    Busy,
    Charging,
    Unavailable,
    UnknownAvailability,
    MissingStart,
    MissionTypeNotAllowed,
    PairRestricted,
    MissingEquipment,
    UnsupportedAction,
    StationAccess,
    StationAction,
    TransferInterfaceMismatch,
    NoLoadDevice,
    NoFreePosition,
    PositionUnavailable,
    MissingLoad,
    DuplicateLoad,
    LoadMismatch,
    UnsupportedLoadType,
    LoadDimensions,
    HandlingRange,
    RobotMassLimit,
    ProfileMassLimit,
    StationMassLimit,
    InvalidLoadData
};

struct CandidateExclusion {
    std::string mission_id;
    std::string robot_id;
    ExclusionReason reason;
    std::string detail;
    std::optional<std::size_t> step_index;

    bool operator==(const CandidateExclusion&) const = default;
};

enum class WaitReason {
    NoAvailableRobot,
    RequestedRobotUnavailable,
    MissingEstimate,
    TemporarilyBlocked,
    NoPathInWindow,
    HigherPriority,
    TimeLimit
};

struct WaitingMission {
    std::string mission_id;
    WaitReason reason;
};

struct Assignment {
    Candidate candidate;
    ApproachCost approach;
};

enum class AssignmentStatus { Complete, NeedsEstimates, Partial };

struct MissingLoadMass {
    std::string mission_id;
    std::size_t step_index{};
    std::size_t operation_index{};

    bool operator==(const MissingLoadMass&) const = default;
};

struct CandidateSet {
    SnapshotId source;
    std::vector<Candidate> candidates;
    std::vector<CandidateExclusion> exclusions;
    std::vector<MissingLoadMass> missing_masses;
};

struct AssignmentResult {
    SnapshotId source;
    AssignmentStatus status{AssignmentStatus::Complete};
    std::vector<Assignment> assignments;
    std::vector<Candidate> estimates_needed;
    std::vector<WaitingMission> waiting;
    std::vector<MissingLoadMass> missing_masses; // По операциям исходного снимка, без дублей по роботам.
};

} // namespace mission_planning_core
