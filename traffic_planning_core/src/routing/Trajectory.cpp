#include "RouteSearch.hpp"
#include "StaticRouting.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace traffic_planning_core::routing {
namespace {

double change(double from, double to) {
    constexpr double circle = 2 * std::numbers::pi;
    return std::remainder(std::remainder(to, circle) - std::remainder(from, circle), circle);
}

double tangent(Point a, Point b) {
    return std::atan2(b.y - a.y, b.x - a.x);
}

double orientation(const Edge& edge, double direction) {
    if (!edge.heading) return direction;
    if (edge.heading_reference == HeadingReference::Global) return *edge.heading;
    return direction + *edge.heading;
}

std::expected<void, PlanningError> check_height(const SearchSpace& space, const Edge& edge) {
    if (edge.max_height) {
        const auto top = space.footprint->height_m();
        if (!top) return std::unexpected(PlanningError::MissingHeight);
        if (*top > *edge.max_height) return std::unexpected(PlanningError::NoRoute);
    }
    if (edge.min_device_height) {
        if (!space.device_height_m) return std::unexpected(PlanningError::MissingHeight);
        if (*space.device_height_m < *edge.min_device_height) return std::unexpected(PlanningError::NoRoute);
    }
    return {};
}

double zone_limit(const SearchSpace& space, const OccupiedArea& area) {
    auto speed = space.speed_limit_mps;
    for (const auto& [id, zone] : space.graph.zones) {
        if (!area.touches(zone.vertices)) continue;
        if (zone.kind == ZoneKind::Blocked) return 0;
        speed = std::min(speed, *zone.max_speed);
    }
    return speed;
}

bool fits_corridor(const OccupiedArea& area, Point origin, Point measured, double direction,
                   const EdgeCorridor& corridor, double deviation) {
    // Ось коридора закреплена на карте даже при смещении старта по State.
    if (corridor.reference == CorridorReference::Center) {
        const auto offset = (measured.y - origin.y) * std::cos(direction) -
                            (measured.x - origin.x) * std::sin(direction);
        return std::max(offset, 0.) + deviation <= corridor.left &&
               std::max(-offset, 0.) + deviation <= corridor.right;
    }
    const auto normal = direction + std::numbers::pi / 2;
    const auto bounds = area.project(normal);
    const auto center = origin.x * std::cos(normal) + origin.y * std::sin(normal);
    return bounds.maximum - center <= corridor.left && center - bounds.minimum <= corridor.right;
}

struct Segment {
    Point end;
    double direction;
    double heading;
};

std::vector<Segment> segments(const TransportNetwork& graph, const Edge& edge) {
    auto previous = graph.nodes.at(edge.from).point.position;
    std::vector<Segment> path;
    const auto append = [&](Point next) {
        const double direction = tangent(previous, next);
        path.push_back({next, direction, orientation(edge, direction)});
        previous = next;
    };
    for (Point point : edge.shape) append(point);
    append(graph.nodes.at(edge.to).point.position);
    return path;
}

// На стыке двух звеньев кривой делим изменение курса между звеньями.
// В узле принятия решений отдельно проверяем вращение перед выездом.
std::optional<double> continuation(const TransportNetwork& graph, const NetworkEdge& record) {
    if (!record.next_in_transit) return std::nullopt;
    const auto& edge = graph.edges.at(*record.next_in_transit).edge;
    return entry_heading(graph, edge);
}

class Trajectory {
public:
    Trajectory(const SearchSpace& space, Pose start) : space_(space), pose_(start) {}

    std::expected<OccupiedArea, PlanningError> follow(const NetworkEdge& record,
                                                     std::optional<double> progress_m = {}) {
        const auto& graph = space_.graph;
        const auto& edge = record.edge;
        if (const auto valid = check_height(space_, edge); !valid) return std::unexpected(valid.error());
        const auto& from = graph.nodes.at(edge.from);
        const auto& to = graph.nodes.at(edge.to);
        const auto path = segments(graph, edge);
        OccupiedArea area;
        std::size_t first = 0;
        if (progress_m) {
            double covered = 0;
            auto previous = from.point.position;
            while (first + 1 < path.size()) {
                const Point next = path[first].end;
                covered += std::hypot(next.x - previous.x, next.y - previous.y);
                if (covered > *progress_m) break;
                previous = next;
                ++first;
            }
        } else if (from.point.rules.usage != NodeUsage::Transit) {
            if (auto result = turn_at(from, path.front().heading, area); !result) return std::unexpected(result.error());
        }
        for (std::size_t i = first; i < path.size(); ++i) {
            const auto& segment = path[i];
            const auto next = i + 1 < path.size() ? std::optional{path[i + 1].heading} : continuation(graph, record);
            double end_heading = segment.heading;
            if (next) end_heading += change(segment.heading, *next) / 2;
            const auto rotation = change(pose_.heading_rad, end_heading);
            if (edge.max_rotation_speed == 0 && std::abs(rotation) > 1e-12) {
                return std::unexpected(PlanningError::NoRoute);
            }
            auto part = sweep(*space_.footprint, {pose_, segment.end, rotation});
            if (!part) return std::unexpected(PlanningError::InvalidGeometry);
            const auto origin = i ? path[i - 1].end : from.point.position;
            if (edge.corridor && !fits_corridor(*part, origin, pose_.position, segment.direction,
                                                *edge.corridor, space_.footprint->deviation_m())) {
                return std::unexpected(PlanningError::NoRoute);
            }
            area.append(std::move(*part));
            pose_ = {segment.end, end_heading};
        }
        if (to.point.heading) {
            if (auto result = turn_at(to, *to.point.heading, area); !result) return std::unexpected(result.error());
        }
        return area;
    }

    Pose pose() const { return pose_; }

private:
    std::expected<void, PlanningError> turn_at(const NetworkNode& node, double heading, OccupiedArea& area) {
        const auto angle = change(pose_.heading_rad, heading);
        if (std::abs(angle) < 1e-12) return {};
        if (!node.allows_rotation() || !space_.footprint->can_rotate_in_place()) {
            return std::unexpected(PlanningError::NoRoute);
        }
        auto turn = sweep(*space_.footprint, {pose_, pose_.position, angle});
        if (!turn) return std::unexpected(PlanningError::InvalidGeometry);
        area.append(std::move(*turn));
        pose_.heading_rad = heading;
        return {};
    }

    const SearchSpace& space_;
    Pose pose_;
};

} // namespace

double entry_heading(const TransportNetwork& graph, const Edge& edge) {
    const auto from = graph.nodes.at(edge.from).point.position;
    const auto to = edge.shape.empty() ? graph.nodes.at(edge.to).point.position : edge.shape.front();
    return orientation(edge, tangent(from, to));
}

std::expected<OccupiedArea, GeometryError> SearchSpace::stop_area(const Node& node, double heading_rad) const {
    auto area = occupy(*footprint, {node.position, heading_rad});
    if (!area) return std::unexpected(area.error());
    const auto& tolerance = node.position_tolerance;
    const double node_tolerance = tolerance ? std::max(tolerance->a, tolerance->b) : 0.;
    // Оба допуска отсчитываются от одного узла. Защищаем весь диапазон без двойного запаса.
    const double position = std::max(node_tolerance, position_tolerance_m);
    const auto angle = std::min(node.heading_tolerance.value_or(0), std::numbers::pi);
    const auto extra = position + footprint->radius_m() * (2 * std::sin(angle / 2));
    if (!std::isfinite(extra)) return std::unexpected(GeometryError::InvalidPose);
    return std::move(*area).with_position_error(extra);
}

std::expected<motion::Leg, PlanningError> SearchSpace::leg(const NetworkEdge& record, Pose start,
                                                          std::optional<double> offset) const {
    motion::Leg result{record.length_m - offset.value_or(0), speed_limit_mps};
    if (footprint) {
        Trajectory trajectory(*this, start);
        auto swept = trajectory.follow(record, offset);
        if (!swept) return std::unexpected(swept.error());
        auto end = stop_area(graph.nodes.at(record.edge.to).point, trajectory.pose().heading_rad);
        if (!end) return std::unexpected(PlanningError::InvalidGeometry);
        result.speed_mps = zone_limit(*this, *swept);
        result.swept = std::move(*swept);
        result.at_end = std::move(*end);
        result.heading_rad = trajectory.pose().heading_rad;
    }
    result.speed_mps = motion::effective_speed(speed_limit_mps, record, result.speed_mps);
    if (result.speed_mps <= 0) return std::unexpected(PlanningError::NoRoute);
    return result;
}

std::expected<motion::RemainingPath, PlanningError> remaining_path(const motion::AssessmentInput& input,
    const motion::Progress& progress, const GeometryProfile* profile) {
    const auto space = robot_space(input.graph, input.robot, profile, input.execution.position_tolerance_m);
    if (!space) return std::unexpected(space.error());
    const auto& sample = progress.sample;
    const auto& node = input.graph.nodes.at(sample.node_id).point;
    Pose start{sample.position.value_or(node.position), space->initial_heading_rad};
    motion::RemainingPath path;
    if (space->footprint) {
        // Без координат сохраняем весь допуск, в котором принимаем позу у этого узла.
        auto actual = sample.position
            ? occupy(*space->footprint, start)
            : space->stop_area(node, start.heading_rad);
        if (!actual) return std::unexpected(PlanningError::InvalidGeometry);
        path.current = std::move(*actual);
    }
    for (auto i = sample.visit; i < input.execution.edges.size(); ++i) {
        const auto& record = input.graph.edges.at(input.execution.edges[i]);
        const bool ongoing = i == sample.visit && sample.edge_id.has_value();
        const auto offset = ongoing ? std::optional{progress.offset_m} : std::nullopt;
        auto leg = space->leg(record, start, offset);
        if (!leg) return std::unexpected(leg.error());
        const auto& issued = input.execution.issued_speed_limits_mps;
        if (i < issued.size() && issued[i]) leg->speed_mps = std::min(leg->speed_mps, *issued[i]);
        start = {input.graph.nodes.at(record.edge.to).point.position, leg->heading_rad};
        path.legs.push_back(std::move(*leg));
    }
    return path;
}

std::expected<Traversal, PlanningError> SearchSpace::traverse(const std::string& start,
    std::span<const std::string> edges, double heading_rad) const {
    Traversal result;
    std::vector<double> limits;
    if (footprint) {
        Trajectory motion(*this, {graph.nodes.at(start).point.position, heading_rad});
        auto& geometry = result.geometry.emplace();
        for (const auto& id : edges) {
            auto area = motion.follow(graph.edges.at(id));
            if (!area) return std::unexpected(area.error());
            const double speed = zone_limit(*this, *area);
            if (speed == 0) return std::unexpected(PlanningError::NoRoute);
            limits.push_back(speed);
            geometry.edges.push_back(std::move(*area));
        }
        result.heading_rad = motion.pose().heading_rad;
    }
    auto metrics = measure(edges, limits);
    if (!metrics) return std::unexpected(PlanningError::NoRoute);
    result.metrics = *metrics;
    return result;
}

} // namespace traffic_planning_core::routing
