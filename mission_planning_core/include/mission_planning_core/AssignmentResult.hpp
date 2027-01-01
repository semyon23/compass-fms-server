#pragma once

#include "mission_planning_core/PairEstimate.hpp"

#include <compare>
#include <cstddef>
#include <memory>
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
    std::optional<std::size_t> operation_index{};
    std::optional<std::string> position{};

    bool operator==(const CandidateExclusion&) const = default;
};

enum class WaitReason {
    NoAvailableRobot,
    RequestedRobotUnavailable,
    MissingEstimate,
    TemporarilyBlocked,
    NoPathInWindow,
    HigherPriority,
    TimeLimit,
    RobotAssignedElsewhere,
    NoCompatibleSlot,
    NoFreeSlot,
    SlotAssignedElsewhere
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
enum class EstimateRequest { None, Initial, WithTraffic };

struct MissingLoadMass {
    std::string mission_id;
    std::size_t step_index{};
    std::size_t operation_index{};

    bool operator==(const MissingLoadMass&) const = default;
};

enum class QueueTier { Critical, Protected, High, Normal, Low, Charging, Parking };

// Сравнивается до стоимости назначения. Возраст влияет на ранг только внутри защиты.
struct QueueRank {
    QueueTier tier;
    std::optional<QueueTime> protected_queued_at;
    std::size_t charging_rank{}; // Только для распределения зарядных мест.

    auto operator<=>(const QueueRank&) const = default;
};

struct QueueEntry {
    std::string mission_id;
    QueueRank rank;

    bool operator==(const QueueEntry&) const = default;
};

struct CandidateSet {
    SnapshotId source;
    std::vector<Candidate> candidates;
    std::vector<CandidateExclusion> exclusions;
    std::vector<MissingLoadMass> missing_masses;
    std::vector<QueueEntry> queue;
};

struct ConfirmedAssignments {
    SnapshotId source;
    std::vector<Candidate> assignments; // Итог применения всей группы, включая частичное применение.
};

struct SkipUpdate {
    std::string mission_id;
    QueueTime queued_at;
    std::size_t confirmed_skips{}; // Новое значение для этой постановки в очередь, не приращение.

    bool operator==(const SkipUpdate&) const = default;
};

struct QueueReview {
    SnapshotId source;
    std::vector<SkipUpdate> skips;

    bool operator==(const QueueReview&) const = default;
};

namespace assignment {
struct SearchState;
}

// Control может вернуть непрозрачный снимок прерванного поиска в следующем цикле.
using AssignmentCheckpoint = std::shared_ptr<const assignment::SearchState>;

// Если время закончилось во время внешнего запроса, повторный расчёт уже не нужен.
struct TimeLimitFallback {
    std::vector<Assignment> assignments;
    std::vector<WaitingMission> waiting;
};

struct AssignmentResult {
    SnapshotId source;
    AssignmentStatus status{AssignmentStatus::Complete};
    std::vector<Assignment> assignments;
    std::vector<Candidate> estimates_needed;
    std::vector<WaitingMission> waiting;
    std::vector<MissingLoadMass> missing_masses; // По операциям исходного снимка, без дублей по роботам.
    EstimateRequest estimate_request{EstimateRequest::None}; // Один вид запроса для всего estimates_needed.
    std::optional<TimeLimitFallback> on_time_limit{}; // Только при NeedsEstimates, для того же снимка.

    AssignmentCheckpoint checkpoint{}; // Только для возобновления. Не даёт права назначать робота.

    // Evidence from this search. Consumers can inspect exclusions without repeating preparation.
    std::vector<CandidateExclusion> exclusions{};
    std::vector<QueueEntry> queue{};

    [[nodiscard]] AssignmentResult finish_at_time_limit() &&;
};

} // namespace mission_planning_core
