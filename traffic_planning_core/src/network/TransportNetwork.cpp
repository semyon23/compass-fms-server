#include "traffic_planning_core/model/TransportNetwork.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace traffic_planning_core {

bool PositionTolerance::contains(Point center, Point position) const {
    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(angle) || a < 0. || b < 0.) return false;
    const double x = position.x - center.x, y = position.y - center.y;
    if (a == 0. || b == 0.) return x == 0. && y == 0.;
    if (a == b) return std::hypot(x, y) <= a;
    const double c = std::cos(angle), s = std::sin(angle);
    return std::hypot((c * x + s * y) / a, (c * y - s * x) / b) <= 1.;
}

PositionTolerance Node::start_tolerance(double radius_m) const {
    if (!position_tolerance) return {radius_m, radius_m};
    // В Order помещается один эллипс. Ограничиваем обе полуоси и сохраняем более узкую ось карты.
    auto result = *position_tolerance;
    result.a = std::min(radius_m, result.a);
    result.b = std::min(radius_m, result.b);
    if (result.b > result.a) {
        std::swap(result.a, result.b);
        result.angle = std::remainder(result.angle + std::numbers::pi / 2., std::numbers::pi);
    }
    return result;
}

bool TransportNetwork::is_crossing_path(const NetworkNode& node, std::size_t index) const {
    const auto& link = transitions.at(index);
    if (node.point.id == link.from || node.point.id == link.to) return false;
    const auto& path = crossing_paths.at(index);
    if (!node.approach_sections.contains(path.section)) return true;
    return std::ranges::any_of(path.conflicts, [&](auto other) {
        return std::ranges::find(node.incoming_transitions, other) != node.incoming_transitions.end() ||
               std::ranges::find(node.outgoing_transitions, other) != node.outgoing_transitions.end();
    });
}

bool TransportNetwork::obstructs_crossing(const NetworkNode& node, const OccupiedArea& stop) const {
    if (node.junction) return true;
    if (crossing_paths.empty()) return false;
    // Допуск исполнения или измеренное смещение могут выйти за пределы подготовленного индекса.
    if (!stop.bounds_inside_square(node.point.position, indexed_stop_radius_m)) {
        for (std::size_t i = 0; i < crossing_paths.size(); ++i) {
            if (is_crossing_path(node, i) && stop.overlaps(crossing_paths[i].swept)) return true;
        }
        return false;
    }
    for (const auto index : node.crossing_paths) {
        if (stop.overlaps(crossing_paths.at(index).swept)) return true;
    }
    return false;
}

bool NetworkNode::allows_stop() const {
    return point.rules.usage != NodeUsage::Transit && point.rules.stop != Permission::Forbidden;
}

bool NetworkNode::allows_destination() const {
    return allows_stop() && !junction && point.rules.destination != Permission::Forbidden;
}

bool NetworkNode::allows_rotation() const {
    return allows_stop() && point.rules.rotation != Permission::Forbidden;
}

std::vector<std::string> TransportNetwork::destinations(std::string_view id) const {
    if (const auto node = nodes.find(id); node != nodes.end()) {
        if (node->second.allows_destination()) return {node->first};
        return {};
    }

    std::vector<std::string> result;
    const auto station = stations.find(id);
    if (station == stations.end()) return result;
    for (const auto& approach : station->second.approaches) {
        if (nodes.at(approach).allows_destination()) result.push_back(approach);
    }
    return result;
}

} // namespace traffic_planning_core
