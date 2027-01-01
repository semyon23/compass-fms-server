#include "motion/MotionAssessment.hpp"
#include "geometry/Polygon.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace traffic_planning_core {

namespace {

// Без явного коридора точка пути должна оставаться под физическим корпусом.
// Груз и защитные поля не расширяют область допустимых наблюдений.
bool covers(const GeometryProfile* profile, std::optional<double> heading, Point position, Point target) {
    if (position == target) return true;
    if (!profile || !heading || !std::isfinite(*heading)) return false;
    const auto dx = target.x - position.x;
    const auto dy = target.y - position.y;
    const auto c = std::cos(*heading);
    const auto s = std::sin(*heading);
    const Point local{dx * c + dy * s, dy * c - dx * s};
    return std::ranges::any_of(profile->body, [&](const Polygon& body) {
        return !body.empty() && geometry::touches_polygon(local, local, body);
    });
}

} // namespace

bool ExecutionState::at_node(std::size_t visit, const Node& node, Point position,
                             const GeometryProfile* profile, std::optional<double> heading) const {
    if (visit == 0 && start_position_tolerance_m)
        return node.start_tolerance(*start_position_tolerance_m).contains(node.position, position);
    if (position_tolerance_m)
        return std::hypot(position.x - node.position.x, position.y - node.position.y) <= *position_tolerance_m;
    if (node.position_tolerance) return node.position_tolerance->contains(node.position, position);
    return covers(profile, heading, position, node.position);
}

} // namespace traffic_planning_core

namespace traffic_planning_core::motion {
namespace {

bool nonnegative(double value) {
    return std::isfinite(value) && value >= 0;
}

bool valid_limits(const ExecutionState& execution) {
    if (execution.max_observation_age.count() < 0 || !nonnegative(execution.stop_margin_m())) return false;
    if (execution.start_position_tolerance_m && !nonnegative(*execution.start_position_tolerance_m)) return false;
    const auto& issued = execution.issued_speed_limits_mps;
    if (!issued.empty() && issued.size() != execution.base_end) return false;
    for (const auto& limit : issued) {
        if (limit && (!std::isfinite(*limit) || *limit <= 0)) return false;
    }
    return true;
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

bool within_route(const AssessmentInput& input, const Edge& edge, const MotionObservation& sample,
                  Point projected, long double lateral) {
    if (const auto fixed = input.execution.position_tolerance_m) return std::abs(lateral) <= *fixed;
    // Полный контур с грузом и поворотом дополнительно проверяется в Trajectory::follow.
    if (edge.corridor) return lateral >= -edge.corridor->right && lateral <= edge.corridor->left;
    return covers(input.profile, sample.heading_rad, *sample.position, projected);
}

// Поиск идёт только по звеньям подтверждённого ребра. Две различные позиции
// на самопересечении не дают права выбрать более позднее прохождение.
std::optional<double> project(const AssessmentInput& input, const Edge& edge, const MotionObservation& sample) {
    const auto point = *sample.position;
    const auto& graph = input.graph;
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
        const Point projected{static_cast<double>(from.x + t * dx), static_cast<double>(from.y + t * dy)};
        if (t >= 0 && t <= 1 && within_route(input, edge, sample, projected, (dx * y - dy * x) / length)) {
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
    const auto& graph = input.graph;
    const auto& execution = input.execution;
    if (sample.visit > execution.edges.size()) return std::nullopt;
    const auto& node = sample.visit == 0 ? execution.origin : graph.edges.at(execution.edges[sample.visit - 1]).edge.to;
    if (sample.node_id != node) return std::nullopt;
    if (sample.position && (!std::isfinite(sample.position->x) || !std::isfinite(sample.position->y))) {
        return std::nullopt;
    }
    if (!sample.edge_id) {
        if (sample.position && !execution.at_node(sample.visit, graph.nodes.at(node).point, *sample.position,
                                                  input.profile, sample.heading_rad))
            return std::nullopt;
        return 0.;
    }
    if (!sample.position || sample.visit >= execution.edges.size() ||
        execution.edges[sample.visit] != *sample.edge_id) return std::nullopt;
    const auto& record = graph.edges.at(*sample.edge_id);
    const auto distance = project(input, record.edge, sample);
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
    if (!execution.position_tolerance_m && input.robot.geometry)
        sample.heading_rad = input.robot.geometry->heading_rad;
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
    if (it != state.observations.end() && it->second.execution.same_step(execution.id)) {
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
