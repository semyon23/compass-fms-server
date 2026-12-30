#include "Polygon.hpp"

#include <algorithm>
#include <cmath>

namespace traffic_planning_core::geometry {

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

static long double distance_to_segment(Point p, Point a, Point b) {
    const long double x = static_cast<long double>(p.x) - a.x, y = static_cast<long double>(p.y) - a.y;
    const long double dx = static_cast<long double>(b.x) - a.x, dy = static_cast<long double>(b.y) - a.y;
    const auto length_sq = dx * dx + dy * dy;
    const auto t = length_sq == 0 ? 0.L : std::clamp((x * dx + y * dy) / length_sq, 0.L, 1.L);
    return std::hypot(x - t * dx, y - t * dy);
}

namespace {

// Расстояние между проекциями — нижняя граница расстояния между контурами.
struct Bounds {
    Point low;
    Point high;

    explicit Bounds(const Polygon& contour) : low(contour.front()), high(low) {
        for (const auto& point : contour) {
            low.x = std::min(low.x, point.x);
            low.y = std::min(low.y, point.y);
            high.x = std::max(high.x, point.x);
            high.y = std::max(high.y, point.y);
        }
    }

    bool farther_than(const Bounds& other, double margin) const {
        return low.x - other.high.x > margin || other.low.x - high.x > margin ||
               low.y - other.high.y > margin || other.low.y - high.y > margin;
    }
};

} // namespace

bool within_distance(const Polygon& first, const Polygon& second, double margin) {
    if (Bounds(first).farther_than(Bounds(second), margin)) return false;
    if (touches_polygon(first.front(), first.front(), second) ||
        touches_polygon(second.front(), second.front(), first)) return true;
    Point a = first.back();
    for (Point b : first) {
        Point c = second.back();
        for (Point d : second) {
            if (intersects(a, b, c, d)) return true;
            if (margin > 0 && (distance_to_segment(a, c, d) <= margin ||
                               distance_to_segment(c, a, b) <= margin)) return true;
            c = d;
        }
        a = b;
    }
    return false;
}

Polygon convex_hull(Polygon points) {
    std::ranges::sort(points, [](Point a, Point b) {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
    points.erase(std::unique(points.begin(), points.end()), points.end());
    if (points.size() <= 2) return points;
    Polygon hull;
    const auto append = [&](Point p, std::size_t base) {
        while (hull.size() >= base + 2 && turn(hull[hull.size() - 2], hull.back(), p) <= 0) hull.pop_back();
        hull.push_back(p);
    };
    for (Point p : points) append(p, 0);
    const auto base = hull.size() - 1;
    for (auto it = points.rbegin() + 1; it != points.rend(); ++it) append(*it, base);
    hull.pop_back();
    return hull;
}

Polygon transform(const Polygon& shape, Pose pose) {
    Polygon result;
    result.reserve(shape.size());
    const auto c = std::cos(pose.heading_rad), s = std::sin(pose.heading_rad);
    for (Point p : shape) {
        result.push_back({pose.position.x + (c * p.x - s * p.y), pose.position.y + (s * p.x + c * p.y)});
    }
    return result;
}

} // namespace traffic_planning_core::geometry
