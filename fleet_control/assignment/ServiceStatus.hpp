#pragma once

#include "missions/Mission.hpp"
#include "planning/service/Planning.hpp"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>

namespace fleet_control::planning::service {

enum class PlaceState { Reserved, Occupied, Unknown };
enum class StopOutcome { NotRequested, Requested, Sent, Rejected, Unknown };

struct ClaimStatus {
    Mission job;
    PlaceState state;
    bool leaving{};
    bool charging_observed{};
    StopOutcome stop{};
};

struct ServiceWait {
    Reason reason;
    std::optional<mission_planning_core::MissionType> type;
    snapshots::Session session;
};

struct Board {
    Policy policy;
    bool reconciled{};
    std::map<std::string, ClaimStatus> places;
    std::set<std::string> protected_nodes;
    std::set<std::string> protected_stations;
    std::map<std::string, ServiceWait> waiting;
    bool waiting_current{};
    bool partial{};
    std::optional<snapshots::WallTime> evaluated_at;
    std::map<std::pair<std::string, std::string>, std::set<std::string>> evaluated;
};

} // namespace fleet_control::planning::service
