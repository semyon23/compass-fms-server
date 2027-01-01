#pragma once

#include "planning/assignment/Assignment.hpp"
#include "traffic_planning_core/model/Waiting.hpp"

#include <map>
#include <set>

namespace fleet_control::planning::service {

struct Reading {
    snapshots::Session session;
    snapshots::Milliseconds observed_at;
    std::uint64_t sequence;
    std::optional<double> percent;
    robot::ChargingLimits limits;
};

struct Frame {
    std::shared_ptr<const MapCalculation> source;
    snapshots::SnapshotContext settings;
    std::uint64_t revision;
    std::map<std::string, Reading> readings;
    std::vector<traffic_planning_core::ClearPath> clearances;
    std::vector<traffic_planning_core::ReservationSpace> occupied{};
};

struct Site {
    std::string id;
    traffic_planning_core::StationKind kind;
    std::vector<mission_planning_core::Arrival> approaches;
};

struct Policy {
    std::uint64_t revision{};
    bool clear_path{};
    bool auto_parking{};
    bool auto_charging{};
    std::chrono::seconds idle_timeout{60};
    bool operator==(const Policy&) const = default;
};

} // namespace fleet_control::planning::service
