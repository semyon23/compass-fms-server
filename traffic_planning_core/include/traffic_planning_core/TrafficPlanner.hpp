#pragma once

#include "traffic_planning_core/ExecutionFeedback.hpp"
#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <expected>

namespace traffic_planning_core {

class TrafficPlanner {
    static std::optional<PlanningEnvironment> with_observed_loads(const PlanningRequest& request);

public:
    [[nodiscard]] std::expected<PlanningEnvironment, PlanningError>
    prepare_environment(EnvironmentId id) const;

    [[nodiscard]] std::expected<PlanningEnvironment, NetworkIssues>
    prepare_environment(EnvironmentId id, NetworkDefinition definition,
                        std::vector<GeometryProfile> profiles = {}) const;

    [[nodiscard]] std::expected<PlanningResult, PlanningError>
    plan(const PlanningRequest& request) const;

    [[nodiscard]] std::expected<RouteEstimate, PlanningError>
    evaluate_route(const PlanningRequest& request, const MovementRequest& candidate) const;

    [[nodiscard]] std::expected<PlanningState, PlanningError>
    apply_feedback(const PlanningState& state, const PlanningResult& result,
                   const ExecutionFeedback& feedback) const;
};

} // namespace traffic_planning_core
