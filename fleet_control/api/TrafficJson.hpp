#pragma once

#include "fleet/PlanningFleet.hpp"
#include "assignment/ServiceStatus.hpp"
#include "assignment/Requirements.hpp"
#include "planning/movement/Traffic.hpp"

#include <span>

struct Mission;

namespace fleet_control::planning::api {

struct TrafficSnapshot {
    std::string instance;
    std::uint64_t revision;
    std::string map_instance;
    snapshots::ClockSample captured;
    snapshots::Milliseconds timeout;
    movement::TrafficFrame frame;
    TrafficRoster roster;
    std::map<std::string, std::string> attempts{};
    std::map<std::string, nlohmann::json> visits{};
    bool visits_complete{};
    service::Board services{};
    requirements::Stations station_rules{};

    [[nodiscard]] nlohmann::json attempt(const std::string& mission) const {
        const auto found = attempts.find(mission);
        if (found == attempts.end()) return nullptr;
        return found->second;
    }
};

void collect_visits(TrafficSnapshot& snapshot, std::span<const Mission* const> active, bool loaded);
[[nodiscard]] nlohmann::json station_summary(const TrafficSnapshot& snapshot, bool complete);
[[nodiscard]] nlohmann::json traffic_json(const TrafficSnapshot& snapshot);

} // namespace fleet_control::planning::api
