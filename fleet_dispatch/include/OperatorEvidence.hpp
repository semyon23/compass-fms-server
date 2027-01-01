#pragma once

#include "fleet_dispatch.pb.h"
#include "vda5050.hpp"

#include <algorithm>
#include <string>

namespace operator_evidence {

inline bool current(const fms::dispatch::v1::OperatorContext& context, const fms::v1::RobotStatus& status,
                    const std::string& instance, bool require_sample) {
    if (instance.empty() || context.dispatch_instance() != instance || !context.command_id().starts_with("op-"))
        return false;
    const auto& order = status.observed_order();
    if (!order.has_sample() || order.sample().observation_epoch() != context.observation_epoch()) return false;
    if (!require_sample) return true;
    return context.has_header_id() && order.sample().header_id() == context.header_id() &&
           status.mission_id() == context.mission_id();
}

inline bool matches(const vda5050::State& state, const vda5050::ActionState& action, const std::string& type) {
    if (action.action_type && *action.action_type != type) return false;
    return std::ranges::count(state.instant_action_states, action.action_id, &vda5050::ActionState::action_id) == 1;
}

} // namespace operator_evidence
