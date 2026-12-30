#pragma once

#include "mission_planning_core/Compatibility.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace mission_planning_core {

struct SnapshotId {
    std::string map_id;
    std::uint64_t map_version{};
    std::uint64_t sequence{}; // Control меняет номер при изменении исходных данных расчёта.

    bool operator==(const SnapshotId&) const = default;
};

using QueueTime = std::chrono::sys_time<std::chrono::milliseconds>;

enum class Availability { Unknown, Ready, Busy, Charging, Unavailable };
enum class MissionType { Work, Parking, Charging, ClearPath };
enum class MissionPriority { Low, Normal, High, Critical };

struct RobotSnapshot {
    std::string robot_id;
    std::optional<std::string> start_node_id;
    Availability availability{Availability::Unknown};
    std::string unavailability_reason;
    std::vector<MissionType> allowed_mission_types;
    RobotCapabilities capabilities;
    std::vector<Load> current_loads;

    [[nodiscard]] std::size_t load_capacity() const { return capabilities.load_positions.size(); }
};

struct MissionRequest {
    std::string mission_id;
    MissionType type{MissionType::Work};
    MissionPriority priority{MissionPriority::Normal};
    std::optional<std::string> requested_robot_id;
    MissionRequirements requirements;
    QueueTime queued_at{};
    std::size_t confirmed_skips{};
};

struct PairConstraint {
    std::string mission_id;
    std::string robot_id;
    std::string reason;
};

struct AssignmentSnapshot {
    SnapshotId id;
    QueueTime calculation_time{};
    std::vector<RobotSnapshot> robots;
    std::vector<MissionRequest> missions;
    std::vector<PairConstraint> pair_constraints;
};

} // namespace mission_planning_core
