#include "NetworkBuilder.hpp"

#include <algorithm>
#include <cmath>

namespace traffic_planning_core::network {
namespace {

long double turn(Point a, Point b, Point c) {
    const long double x = a.x, y = a.y;
    return (b.x - x) * (c.y - y) - (b.y - y) * (c.x - x);
}

bool between(Point a, Point b, Point c) {
    return std::min(a.x, c.x) <= b.x && b.x <= std::max(a.x, c.x) &&
           std::min(a.y, c.y) <= b.y && b.y <= std::max(a.y, c.y);
}

bool intersects(Point a, Point b, Point c, Point d) {
    const auto abc = turn(a, b, c), abd = turn(a, b, d);
    const auto cda = turn(c, d, a), cdb = turn(c, d, b);
    if (abc == 0 && between(a, c, b)) return true;
    if (abd == 0 && between(a, d, b)) return true;
    if (cda == 0 && between(c, a, d)) return true;
    if (cdb == 0 && between(c, b, d)) return true;
    return abc * abd < 0 && cda * cdb < 0;
}

bool touches_polygon(Point a, Point b, const std::vector<Point>& polygon) {
    bool inside = false;
    Point previous = polygon.back();
    for (Point next : polygon) {
        if (intersects(a, b, previous, next)) return true;
        // Если граница не пересечена, достаточно проверить один конец отрезка.
        if ((previous.y > a.y) != (next.y > a.y) &&
            (turn(previous, next, a) > 0) == (next.y > previous.y)) {
            inside = !inside;
        }
        previous = next;
    }
    return inside;
}

bool touches_zone(const TransportNetwork& graph, const Edge& edge, const Zone& zone) {
    Point previous = graph.nodes.at(edge.from).point.position;
    for (const Point next : edge.shape) {
        if (touches_polygon(previous, next, zone.vertices)) return true;
        previous = next;
    }
    return touches_polygon(previous, graph.nodes.at(edge.to).point.position, zone.vertices);
}

bool simple_polygon(const std::vector<Point>& points) {
    const auto n = points.size();
    if (n < 3) return false;
    for (const auto& p : points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    }
    for (std::size_t i = 0; i < n; ++i) {
        const auto a = points[i], b = points[(i + 1) % n], c = points[(i + 2) % n];
        if (a == b || (turn(a, b, c) == 0 && !between(a, b, c))) return false;
        for (std::size_t j = i + 2; j < n; ++j) {
            if (i == 0 && j == n - 1) continue;
            if (intersects(a, b, points[j], points[(j + 1) % n])) return false;
        }
    }
    return true;
}

} // namespace

bool valid_zone(const Zone& zone) {
    if (!simple_polygon(zone.vertices)) return false;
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
            if (record.zone_speed_limit && *record.zone_speed_limit <= limit) continue;
            if (touches_zone(graph, record.edge, zone)) record.zone_speed_limit = limit;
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
            if (turn(previous, result.back(), next) != 0 || !between(previous, result.back(), next)) break;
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
