#pragma once

#include "mission_planning_core/PairEstimate.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace mission_planning_core {

struct CandidateSet {
    SnapshotId source;
    std::vector<Candidate> candidates;
    std::vector<PairConstraint> exclusions;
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

struct AssignmentResult {
    SnapshotId source;
    AssignmentStatus status{AssignmentStatus::Complete};
    std::vector<Assignment> assignments;
    std::vector<Candidate> estimates_needed;
    std::vector<WaitingMission> waiting;
    std::vector<MissingLoadMass> missing_masses; // По операциям исходного снимка, без дублей по роботам.
};

} // namespace mission_planning_core
