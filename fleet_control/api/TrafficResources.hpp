#pragma once

#include "api/TrafficJson.hpp"

namespace fleet_control::planning::api {

[[nodiscard]] const char* decision(traffic_planning_core::Decision value);
[[nodiscard]] const char* flow_reason(traffic_planning_core::FlowReason value);
[[nodiscard]] const char* held(movement::Hold value);
[[nodiscard]] nlohmann::json base_reasons(traffic_planning_core::Decision choice,
                                          const std::optional<traffic_planning_core::BaseReview>& base);
[[nodiscard]] std::string utc(snapshots::WallTime time);
[[nodiscard]] std::string utc(const TrafficSnapshot& snapshot, snapshots::Milliseconds elapsed);
[[nodiscard]] const TrafficMember* linked(const TrafficSnapshot& snapshot, const std::string& robot);
[[nodiscard]] nlohmann::json reservations_json(const TrafficSnapshot& snapshot);
[[nodiscard]] nlohmann::json waits_json(const TrafficSnapshot& snapshot);

} // namespace fleet_control::planning::api
