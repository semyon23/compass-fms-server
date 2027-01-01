#pragma once

#include "fleet_dispatch.pb.h"

#include <cstdint>
#include <string>

namespace charging {

[[nodiscard]] inline bool matches(const fms::dispatch::v1::StopChargingRequest& request,
                                  const fms::v1::RobotStatus& state, const std::string& instance,
                                  std::uint64_t epoch) {
    if (instance.empty() || request.expected_instance_id() != instance || request.robot_id().empty() ||
        request.robot_id() != state.robot_id() || request.mission_id().empty() ||
        (!state.mission_id().empty() && state.mission_id() != request.mission_id())) return false;
    if (!state.localized() || !state.power().charging() || state.driving() ||
        state.connection() != fms::v1::CONNECTION_STATE_ONLINE ||
        request.map_id().empty() || state.pose().map_id() != request.map_id() ||
        request.node_id().empty() || state.last_node_id() != request.node_id()) return false;
    const auto& sample = state.observed_order().sample();
    return state.observed_order().has_sample() && epoch && request.observation_epoch() == epoch &&
           sample.observation_epoch() == epoch && request.has_header_id() && sample.header_id() == request.header_id() &&
           sample.vx() == 0. && sample.vy() == 0. && sample.omega() == 0.;
}

} // namespace charging
