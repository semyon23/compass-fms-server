#pragma once

#include "assignment/Requirements.hpp"
#include "missions/MissionCatalog.hpp"
#include "planning/runtime/PlanningRuntime.hpp"

#include <functional>
#include <map>

namespace fleet_control::planning::assignment {

using Deferred = std::map<std::string, std::string>;
using ServiceGate = std::function<bool(const Mission&)>;
using Commit = std::function<bool(const MissionCatalog::Decisions&)>;

struct Projection {
    snapshots::MissionQueue queue;
    Deferred deferred;
};

[[nodiscard]] mission_planning_core::MissionRequest
mission_request(const Mission& job, const traffic_planning_core::TransportNetwork& network,
                const requirements::Stations& stations);

[[nodiscard]] Projection project(const traffic_planning_core::PlanningEnvironment& environment,
                                 const requirements::Stations& stations, const MissionCatalog& catalog,
                                 const ServiceGate& service_gate = {});

// Каталог и приёмник принадлежат циклу Control. В пул передаются только значения из queue.
[[nodiscard]] Deferred synchronize(MapPlanningContext& map, const requirements::Stations& stations,
                                   const MissionCatalog& catalog, Commit commit, ServiceGate service_gate = {});

[[nodiscard]] runtime::MissionSelection
selection(const compass_config::Missions& settings, snapshots::Milliseconds waiting_allowance,
          std::function<void(MapResult<Applied>)> complete);

} // namespace fleet_control::planning::assignment
