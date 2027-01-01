#pragma once

#include "api/TrafficJson.hpp"

namespace fleet_control::planning::api {

[[nodiscard]] nlohmann::json automation_json(const TrafficSnapshot& snapshot, bool complete);
[[nodiscard]] nlohmann::json place_json(const TrafficSnapshot& snapshot, const std::string& station, bool complete);

} // namespace fleet_control::planning::api
