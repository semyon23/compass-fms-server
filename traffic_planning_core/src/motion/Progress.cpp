#include "motion/MotionAssessment.hpp"
#include "geometry/Polygon.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace traffic_planning_core::motion {
namespace {

bool nonnegative(double value) {
    return std::isfinite(value) && value >= 0;
}

bool valid_limits(const ExecutionState& execution) {
    if (execution.max_observation_age.count() < 0 || !nonnegative(execution.position_tolerance_m)) return false;
    const auto& issued = execution.issued_speed_limits_mps;
    if (!issued.empty() && issued.size() != execution.base_end) return false;
    for (const auto& limit : issued) {
        if (limit && (!std::isfinite(*limit) || *limit <= 0)) return false;
    }
    if (!execution.braking) return true;
    const auto& limits = *execution.braking;
    return std::isfinite(limits.guaranteed_deceleration_mps2) && limits.guaranteed_deceleration_mps2 > 0 &&
           nonnegative(limits.possible_acceleration_mps2) && nonnegative(limits.reserve_m) &&
           limits.reaction.count() >= 0 && limits.extension_lead.count() >= 0;
}

bool valid_path(const TransportNetwork& graph, const ExecutionState& execution) {
    if (!graph.nodes.contains(execution.origin) || execution.base_end > execution.edges.size()) return false;
    auto node = execution.origin;
    const NetworkEdge* previous = nullptr;
    for (const auto& id : execution.edges) {
        const auto it = graph.edges.find(id);
        if (it == graph.edges.end() || it->second.edge.from != node || it->second.edge.max_speed == 0) return false;
        if (previous && previous->next_in_transit && *previous->next_in_transit != id) return false;
        if (previous && !graph.nodes.at(node).point.rules.through) return false;
        previous = &it->second;
        node = previous->edge.to;
    }
    return true;
}

bool valid_operations(const ExecutionState& execution, Milliseconds now) {
    std::set<std::string> ids;
    for (const auto& op : execution.operations) {
        if (op.id.empty() || !ids.insert(op.id).second || op.visit > execution.edges.size()) return false;
        if (op.duration && op.duration->count() < 0) return false;
        if (op.started_at && (op.started_at->count() < 0 || *op.started_at > now)) return false;
    }
    return true;
}

// Поиск идёт только по звеньям подтверждённого ребра. Две различные позиции
// на самопересечении не дают права выбрать более позднее прохождение.
std::optional<double> project(const TransportNetwork& graph, const Edge& edge, Point point, double tolerance) {
    auto from = graph.nodes.at(edge.from).point.position;
    std::optional<double> offset;
    long double prefix = 0;
    for (std::size_t i = 0; i <= edge.shape.size(); ++i) {
        const auto to = i < edge.shape.size() ? edge.shape[i] : graph.nodes.at(edge.to).point.position;
        const long double dx = static_cast<long double>(to.x) - from.x;
        const long double dy = static_cast<long double>(to.y) - from.y;
        const long double x = static_cast<long double>(point.x) - from.x;
        const long double y = static_cast<long double>(point.y) - from.y;
        const auto length = std::hypot(dx, dy);
        const auto t = (x * dx + y * dy) / (length * length);
        if (t >= 0 && t <= 1 && std::hypot(x - t * dx, y - t * dy) <= tolerance) {
            const auto candidate = static_cast<double>(prefix + length * t);
            if (offset && *offset != candidate) return std::nullopt;
            offset = candidate;
        }
        prefix += length;
        from = to;
    }
    return offset;
}

std::optional<double> progress_on_route(const AssessmentInput& input, const MotionObservation& sample) {
    const auto& [graph, execution, robot, now] = input;
    if (sample.visit > execution.edges.size()) return std::nullopt;
    const auto& node = sample.visit == 0 ? execution.origin : graph.edges.at(execution.edges[sample.visit - 1]).edge.to;
    if (sample.node_id != node) return std::nullopt;
    if (sample.position && (!std::isfinite(sample.position->x) || !std::isfinite(sample.position->y))) {
        return std::nullopt;
    }
    if (!sample.edge_id) {
        const auto position = graph.nodes.at(node).point.position;
        if (sample.position && std::hypot(sample.position->x - position.x, sample.position->y - position.y) >
                               execution.position_tolerance_m) return std::nullopt;
        return 0.;
    }
    if (!sample.position || sample.visit >= execution.edges.size() ||
        execution.edges[sample.visit] != *sample.edge_id) return std::nullopt;
    const auto& record = graph.edges.at(*sample.edge_id);
    const auto distance = project(graph, record.edge, *sample.position, execution.position_tolerance_m);
    if (!distance || *distance >= record.length_m) return std::nullopt;
    return distance;
}

bool valid_observation(const MotionObservation& sample) {
    if (sample.speed_mps && !nonnegative(*sample.speed_mps)) return false;
    switch (sample.status) {
    case MotionStatus::Ready:
    case MotionStatus::Operating:
        return !sample.edge_id && (!sample.speed_mps || *sample.speed_mps == 0);
    case MotionStatus::Waiting:
        return !sample.speed_mps || *sample.speed_mps == 0;
    case MotionStatus::Moving:
    case MotionStatus::Interrupted:
        return true;
    }
    return false;
}

bool valid_arrival(const AssessmentInput& input, const MotionObservation& sample) {
    const auto& incoming = input.robot.incoming_edge_id;
    const auto& node = input.graph.nodes.at(sample.node_id);
    if (sample.visit > 0) return !incoming || *incoming == input.execution.edges[sample.visit - 1];
    if (!incoming) return node.point.rules.usage != NodeUsage::Transit;
    if (std::ranges::find(node.incoming, *incoming) == node.incoming.end()) return false;
    const auto& next = input.graph.edges.at(*incoming).next_in_transit;
    return !next || input.execution.edges.empty() || *next == input.execution.edges.front();
}

bool same_step(const ExecutionId& a, const ExecutionId& b) {
    return a.robot_id == b.robot_id && a.environment == b.environment &&
           a.order_id == b.order_id && a.step_id == b.step_id;
}

} // namespace

std::expected<void, PlanningError> validate_execution(const AssessmentInput& input) {
    const auto& execution = input.execution;
    if (input.now.count() < 0 || !valid_limits(execution)) return std::unexpected(PlanningError::InvalidMotionLimits);
    if (execution.id.order_id.empty() || execution.id.step_id.empty() || !valid_path(input.graph, execution) ||
        !valid_operations(execution, input.now)) return std::unexpected(PlanningError::InvalidExecution);
    if (const auto& context = execution.surroundings) {
        if (!std::ranges::all_of(context->no_stop_areas, geometry::simple_polygon) ||
            std::ranges::any_of(context->occupied, &OccupiedArea::empty) ||
            std::ranges::any_of(context->required_exits, &OccupiedArea::empty) ||
            (context->first_blocked_edge && *context->first_blocked_edge >= execution.edges.size())) {
            return std::unexpected(PlanningError::InvalidExecution);
        }
    }
    return {};
}

std::expected<Progress, MotionIssue> locate(const AssessmentInput& input, const PlanningState& state) {
    const auto& execution = input.execution;
    if (!execution.observation) return std::unexpected(MotionIssue::MissingObservation);
    auto sample = *execution.observation;
    if (sample.execution != execution.id) return std::unexpected(MotionIssue::WrongExecution);
    if (!sample.connected) return std::unexpected(MotionIssue::Disconnected);
    if (!sample.localized) return std::unexpected(MotionIssue::Unlocalized);
    if (!valid_observation(sample) || sample.observed_at.count() < 0 || sample.observed_at > input.now) {
        return std::unexpected(MotionIssue::InvalidObservation);
    }
    if (sample.visit > execution.base_end || (sample.edge_id && sample.visit >= execution.base_end)) {
        return std::unexpected(MotionIssue::OutsideBase);
    }
    const auto offset = progress_on_route(input, sample);
    if (!offset || !valid_arrival(input, sample)) return std::unexpected(MotionIssue::UncertainPosition);
    const auto it = state.observations.find(execution.id.robot_id);
    if (it != state.observations.end() && same_step(it->second.execution, execution.id)) {
        const auto& prior = it->second;
        if (execution.id.revision < prior.execution.revision || sample.sequence < prior.sequence ||
            sample.observed_at < prior.observed_at || sample.visit < prior.visit) {
            return std::unexpected(MotionIssue::RegressingProgress);
        }
        if (sample.sequence == prior.sequence) {
            sample.observed_at = prior.observed_at;
            if (sample != prior) return std::unexpected(MotionIssue::InvalidObservation);
        }
        const auto before = progress_on_route(input, prior);
        if (!before || (sample.visit == prior.visit && *offset < *before)) {
            return std::unexpected(MotionIssue::RegressingProgress);
        }
    }
    if (input.now - sample.observed_at > execution.max_observation_age) {
        return std::unexpected(MotionIssue::StaleObservation);
    }
    if (sample.node_id != input.robot.node_id) return std::unexpected(MotionIssue::UncertainPosition);
    return Progress{std::move(sample), *offset};
}

} // namespace traffic_planning_core::motion
