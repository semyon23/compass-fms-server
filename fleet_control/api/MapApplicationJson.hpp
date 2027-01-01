#pragma once

#include "maps/PlanningMaps.hpp"

namespace fleet_control::planning {

[[nodiscard]] nlohmann::json map_issues_json(const std::vector<MapProblem>& issues);
[[nodiscard]] nlohmann::json map_application_json(const std::string& id, const std::string& instance,
                                                   const MapApplication& application);

} // namespace fleet_control::planning
