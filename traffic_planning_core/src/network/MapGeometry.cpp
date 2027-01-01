#include "NetworkBuilder.hpp"
#include "geometry/Polygon.hpp"

#include <algorithm>
#include <cmath>

namespace traffic_planning_core::network {
namespace {

bool touches_zone(const TransportNetwork& graph, const Edge& edge, const Zone& zone) {
    Point previous = graph.nodes.at(edge.from).point.position;
    for (const Point next : edge.shape) {
        if (geometry::touches_polygon(previous, next, zone.vertices)) return true;
        previous = next;
    }
    return geometry::touches_polygon(previous, graph.nodes.at(edge.to).point.position, zone.vertices);
}

} // namespace

bool valid_zone(const Zone& zone) {
    if (!geometry::simple_polygon(zone.vertices)) return false;
    switch (zone.kind) {
    case ZoneKind::Blocked:
        return !zone.max_speed;
    case ZoneKind::SpeedLimit:
        return zone.max_speed && std::isfinite(*zone.max_speed) && *zone.max_speed > 0;
    }
    return false;
}

void apply_static_zones(TransportNetwork& graph) {
    for (const auto& [id, zone] : graph.zones) {
        const double limit = zone.max_speed.value_or(0);
        for (auto& [edge_id, record] : graph.edges) {
            if (record.zone_speed_limit && *record.zone_speed_limit < limit) continue;
            if (!touches_zone(graph, record.edge, zone)) continue;
            if (record.zone_speed_limit != limit) record.limiting_zone_ids.clear();
            record.zone_speed_limit = limit;
            record.limiting_zone_ids.push_back(id);
        }
    }
}

// Сопоставляем только одинаковые ломаные. Дополнительные точки на прямом
// отрезке не меняют физический проезд. Оригинал для исполнения сохраняется.
std::vector<Point> canonical_shape(const TransportNetwork& graph, const Edge& edge) {
    std::vector<Point> result{graph.nodes.at(edge.from).point.position};
    const auto append = [&](Point next) {
        while (result.size() >= 2) {
            const auto previous = result[result.size() - 2];
            if (geometry::turn(previous, result.back(), next) != 0 || !geometry::between(previous, result.back(), next)) break;
            result.pop_back();
        }
        result.push_back(next);
    };
    for (const auto& p : edge.shape) append(p);
    append(graph.nodes.at(edge.to).point.position);
    if (edge.to < edge.from) std::ranges::reverse(result);
    return result;
}

} // namespace traffic_planning_core::network
