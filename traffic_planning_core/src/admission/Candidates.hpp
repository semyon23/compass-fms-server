#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

namespace traffic_planning_core::admission {

struct Candidates {
    PlanningSnapshot snapshot;
    std::map<std::string, RobotPlan, std::less<>> plans{};
    FlowLimits ceilings{};
    std::map<std::string, std::size_t> manoeuvres{};
    void limit(const std::string& id, std::size_t end, FlowReason reason, std::optional<std::string> owner = {});
};

Candidates prepare(const PlanningRequest& request, const PlanningResult& assessment);

} // namespace traffic_planning_core::admission
