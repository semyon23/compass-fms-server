#include "traffic_planning_core/TrafficPlanner.hpp"
#include "network/NetworkBuilder.hpp"
#include "routing/StaticRouting.hpp"

#include <utility>

namespace traffic_planning_core {
namespace {

std::expected<void, PlanningError> check_snapshot(const SnapshotId& id, const PlanningState& state) {
    if (id.environment.map_id.empty()) return std::unexpected(PlanningError::MissingMapId);
    if (!state.last_applied) return {};
    if (id.environment != state.last_applied->environment) {
        return std::unexpected(PlanningError::EnvironmentMismatch);
    }
    if (id.sequence < state.last_applied->sequence) return std::unexpected(PlanningError::StaleSnapshot);
    return {};
}

std::expected<void, PlanningError> check_request(const PlanningRequest& request) {
    if (request.snapshot.id.environment != request.environment.id) {
        return std::unexpected(PlanningError::EnvironmentMismatch);
    }
    return check_snapshot(request.snapshot.id, request.state);
}

} // namespace

std::expected<PlanningEnvironment, PlanningError>
TrafficPlanner::prepare_environment(EnvironmentId id) const {
    if (id.map_id.empty()) return std::unexpected(PlanningError::MissingMapId);
    return PlanningEnvironment{std::move(id)};
}

std::expected<PlanningEnvironment, NetworkIssues>
TrafficPlanner::prepare_environment(EnvironmentId id, NetworkDefinition definition,
                                    std::vector<GeometryProfile> profiles) const {
    if (id.map_id.empty()) return std::unexpected(NetworkIssues{{NetworkError::MissingMapId, {}}});
    auto graph = network::build(std::move(definition));
    if (!graph) return std::unexpected(std::move(graph.error()));
    GeometryProfiles registry;
    NetworkIssues issues;
    for (auto& profile : profiles) {
        const auto key = profile.id;
        if (!valid_profile(profile)) issues.push_back({NetworkError::InvalidProfile, key});
        else if (!registry.emplace(key, std::move(profile)).second) {
            issues.push_back({NetworkError::DuplicateId, key});
        }
    }
    if (!issues.empty()) return std::unexpected(std::move(issues));
    return PlanningEnvironment{std::move(id), std::move(*graph), std::move(registry)};
}

std::expected<PlanningResult, PlanningError>
TrafficPlanner::plan(const PlanningRequest& request) const {
    if (const auto valid = check_request(request); !valid) return std::unexpected(valid.error());
    // Статическая оценка маршрута ещё не позволяет выдать разрешение на движение.
    if (!request.snapshot.movements.empty()) return std::unexpected(PlanningError::RoutingUnavailable);
    return PlanningResult{request.snapshot.id, {}};
}

std::expected<RouteEstimate, PlanningError>
TrafficPlanner::evaluate_route(const PlanningRequest& request, const MovementRequest& candidate) const {
    if (const auto valid = check_request(request); !valid) return std::unexpected(valid.error());
    const auto& graph = request.environment.network();
    if (graph.nodes.empty()) return std::unexpected(PlanningError::RoutingUnavailable);
    const RobotState* robot = nullptr;
    for (const auto& state : request.snapshot.robots) {
        if (state.robot_id != candidate.robot_id || state.robot_id.empty()) continue;
        if (robot) return std::unexpected(PlanningError::DuplicateRobot);
        robot = &state;
    }
    if (!robot) return std::unexpected(PlanningError::UnknownRobot);
    const auto& profiles = request.environment.profiles();
    const GeometryProfile* profile = nullptr;
    if (robot->geometry) {
        const auto it = profiles.find(robot->geometry->profile_id);
        if (it == profiles.end()) return std::unexpected(PlanningError::UnknownProfile);
        profile = &it->second;
    } else if (!profiles.empty()) {
        return std::unexpected(PlanningError::UnknownProfile);
    }
    return routing::evaluate(graph, *robot, candidate.goal_id, request.max_route_expansions, profile);
}

std::expected<PlanningState, PlanningError>
TrafficPlanner::apply_feedback(const PlanningState& state, const PlanningResult& result,
                               const ExecutionFeedback& feedback) const {
    if (feedback.source != result.source) return std::unexpected(PlanningError::FeedbackMismatch);
    if (const auto valid = check_snapshot(result.source, state); !valid) return std::unexpected(valid.error());
    if (!result.plans.empty()) return std::unexpected(PlanningError::RoutingUnavailable);
    if (feedback.status == ApplicationStatus::Discarded) return state;
    auto next = state;
    next.last_applied = result.source;
    return next;
}

} // namespace traffic_planning_core
