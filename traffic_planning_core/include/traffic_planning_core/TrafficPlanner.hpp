#pragma once

#include "traffic_planning_core/DecisionValidation.hpp"
#include "traffic_planning_core/ExecutionFeedback.hpp"
#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"
#include "traffic_planning_core/RouteEvaluation.hpp"

#include <expected>
#include <memory>
#include <span>

namespace traffic_planning_core {

class TrafficPlanner {
    static std::optional<PlanningEnvironment> with_observed_loads(const PlanningRequest& request);

public:
    [[nodiscard]] std::expected<PlanningEnvironment, PlanningError>
    prepare_environment(EnvironmentId id) const;

    [[nodiscard]] std::expected<PlanningEnvironment, NetworkIssues>
    prepare_environment(EnvironmentId id, NetworkDefinition definition,
                        std::vector<GeometryProfile> profiles = {}) const;

    [[nodiscard]] std::expected<PlanningState, PlanningError>
    interrupt(const PlanningState& prior, const Interruption& event) const;

    [[nodiscard]] std::expected<PlanningState, PlanningError>
    interrupt(const PlanningState& prior, std::span<const Interruption> events) const;

    [[nodiscard]] std::expected<PlanningResult, PlanningError>
    plan(const PlanningRequest& request) const;

    // Для асинхронного Control. Корректность не зависит от времени жизни исходных ссылок.
    [[nodiscard]] std::expected<std::shared_ptr<const DecisionBatch>, PlanningError>
    plan_decisions(const PlanningRequest& request) const;

    [[nodiscard]] std::expected<DecisionValidation, PlanningError>
    validate_decision(const DecisionBatch& batch, const PlanningRequest& current) const;

    [[nodiscard]] std::expected<RouteEvaluation, PlanningError>
    prepare_routes(std::shared_ptr<const PlanningEnvironment> environment,
                   std::shared_ptr<const PlanningSnapshot> snapshot, std::shared_ptr<const PlanningState> state,
                   RoutingWindow window, const std::function<bool()>& expired = {}) const;

    [[nodiscard]] std::expected<RouteEstimate, PlanningError>
    evaluate_route(const PlanningRequest& request, const MovementRequest& candidate) const;

    [[nodiscard]] std::expected<PlanningState, PlanningError>
    apply_feedback(const PlanningState& state, const PlanningResult& result,
                   const ExecutionFeedback& feedback) const;

    [[nodiscard]] std::expected<PlanningState, PlanningError>
    apply_feedback(const PlanningState& state, const CommandFeedback& feedback) const;
};

} // namespace traffic_planning_core
