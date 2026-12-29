#pragma once

#include "PbsFixture.hpp"

namespace traffic_planning_core::test {

inline PlanningResult select_base(const MotionFixture& fleet, AdmissionOptions policy = {}, std::size_t branches = 128) {
    return fleet.planner.plan({fleet.environment, fleet.snapshot, fleet.state, {},
                               GroupSearchOptions{branches}, policy}).value();
}

inline RobotPlan choice(const MotionFixture& fleet, std::string id = "R1", AdmissionOptions policy = {}) {
    auto result = select_base(fleet, policy);
    const auto it = std::ranges::find(result.plans, id, &RobotPlan::robot_id);
    return result.plans.at(static_cast<std::size_t>(it - result.plans.begin()));
}

inline void start_from_rest(SippFixture& fleet, const std::string& goal) {
    const auto profile = fleet.execution().braking;
    fleet.snapshot.executions.clear();
    fleet.robot().stationary = StationaryObservation{10, fleet.snapshot.now, Milliseconds{500},
        fleet.environment.network().nodes.at(fleet.robot().node_id).point.position};
    request_move(fleet, "R1", goal);
    fleet.snapshot.movements.front().timing->idle_braking = profile;
}

} // namespace traffic_planning_core::test
