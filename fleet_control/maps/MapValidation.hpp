#pragma once

#include "assignment/Requirements.hpp"
#include "maps/DraftMap.hpp"
#include "planning/environment/MapAdapter.hpp"

namespace fleet_control::planning {

struct MapInspection {
    MapCheck check;
    requirements::Stations stations;
    std::optional<traffic_planning_core::PlanningEnvironment> candidate;
};

// Один разбор для запроса редактора и повторной загрузки записи из Database.
[[nodiscard]] MapInspection inspect_map(traffic_planning_core::EnvironmentId id, const nlohmann::json& body,
                                        std::vector<traffic_planning_core::GeometryProfile> profiles = {});

} // namespace fleet_control::planning
