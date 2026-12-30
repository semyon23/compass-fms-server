#include "geometry/Polygon.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>

namespace traffic_planning_core {
namespace {

bool finite(Point point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

bool convex(const Polygon& polygon) {
    bool left = false, right = false;
    const auto n = polygon.size();
    for (std::size_t i = 0; i < n; ++i) {
        const auto sign = geometry::turn(polygon[i], polygon[(i + 1) % n], polygon[(i + 2) % n]);
        left |= sign > 0;
        right |= sign < 0;
    }
    return !(left && right);
}

Pose interpolate(Motion motion, double fraction) {
    const auto& from = motion.start.position;
    return {{std::lerp(from.x, motion.end.x, fraction), std::lerp(from.y, motion.end.y, fraction)},
            motion.start.heading_rad + motion.turn_rad * fraction};
}

} // namespace

std::expected<OccupiedArea, GeometryError> sweep(const Footprint& footprint, Motion motion) {
    if (!finite(motion.start.position) || !finite(motion.end) || !std::isfinite(motion.start.heading_rad) ||
        !std::isfinite(motion.turn_rad) || std::abs(motion.turn_rad) > 2 * std::numbers::pi) {
        return std::unexpected(GeometryError::InvalidMotion);
    }
    motion.start.heading_rad = std::remainder(motion.start.heading_rad, 2 * std::numbers::pi);
    const bool stationary = motion.start.position == motion.end && motion.turn_rad == 0;
    constexpr double max_angle = std::numbers::pi / 36;
    const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(motion.turn_rad) / max_angle)));
    const auto angle = motion.turn_rad / steps;
    // Для линейного переноса и равномерного поворота ошибка линейной интерполяции
    // любой точки не превышает R * угол² / 8. Расширяем каждый участок на эту величину.
    const auto padding = footprint.padding_m() + footprint.radius_m() * (angle * angle / 8);
    OccupiedArea result;
    result.clearance_ = footprint.clearance_m();
    for (const auto& shape : footprint.physical()) {
        auto first = geometry::transform(shape, motion.start);
        if (!geometry::simple_polygon(first)) return std::unexpected(GeometryError::InvalidMotion);
        const bool solid = convex(shape);
        if (stationary || !solid) {
            result.parts_.push_back({first, motion.start.position, footprint.radius_m() + padding, padding});
        }
        if (stationary) continue;
        auto previous = motion.start.position;
        for (int step = 1; step <= steps; ++step) {
            const auto pose = interpolate(motion, static_cast<double>(step) / steps);
            auto last = geometry::transform(shape, pose);
            if (!std::ranges::all_of(last, finite)) return std::unexpected(GeometryError::InvalidMotion);
            const Point center{std::midpoint(previous.x, pose.position.x), std::midpoint(previous.y, pose.position.y)};
            const auto radius = std::hypot(previous.x - center.x, previous.y - center.y) + footprint.radius_m() + padding;
            if (!std::isfinite(radius)) return std::unexpected(GeometryError::InvalidMotion);
            if (solid) {
                first.insert(first.end(), last.begin(), last.end());
                result.parts_.push_back({geometry::convex_hull(std::move(first)), center, radius, padding});
            } else {
                // Для вогнутого корпуса сохраняем вырезы. Любая новая занятая точка
                // попадает в область через одну из сторон движущегося контура.
                for (std::size_t i = 0; i < first.size(); ++i) {
                    const auto j = (i + 1) % first.size();
                    auto strip = geometry::convex_hull({first[i], first[j], last[i], last[j]});
                    result.parts_.push_back({std::move(strip), center, radius, padding});
                }
            }
            first = std::move(last);
            previous = pose.position;
        }
    }
    return result;
}

std::expected<OccupiedArea, GeometryError> occupy(const Footprint& footprint, Pose pose) {
    return sweep(footprint, {pose, pose.position, 0});
}

double OccupiedArea::additional_gap_m(const OccupiedArea& other, double minimum_m) const {
    return std::max(0., minimum_m - (clearance_ + other.clearance_));
}

bool OccupiedArea::overlaps(const OccupiedArea& other, double minimum_gap_m) const {
    const auto extra = additional_gap_m(other, minimum_gap_m);
    for (const auto& a : parts_) {
        for (const auto& b : other.parts_) {
            if (std::hypot(a.center.x - b.center.x, a.center.y - b.center.y) > a.radius + b.radius + extra) continue;
            if (geometry::within_distance(a.polygon, b.polygon, a.padding + b.padding + extra)) return true;
        }
    }
    return false;
}

bool OccupiedArea::touches(const Polygon& boundary) const {
    if (boundary.empty()) return false;
    return std::ranges::any_of(parts_, [&](const Part& part) {
        return geometry::within_distance(part.polygon, boundary, part.padding);
    });
}

Projection OccupiedArea::project(double axis_rad) const {
    const double x = std::cos(axis_rad), y = std::sin(axis_rad);
    constexpr double infinity = std::numeric_limits<double>::infinity();
    Projection result{infinity, -infinity};
    for (const auto& part : parts_) {
        for (Point vertex : part.polygon) {
            const auto projection = vertex.x * x + vertex.y * y;
            result.minimum = std::min(result.minimum, projection - part.padding);
            result.maximum = std::max(result.maximum, projection + part.padding);
        }
    }
    return result;
}

bool OccupiedArea::bounds_inside_square(Point center, double half_size_m) const {
    // Описанные окружности уже включают запас. Выход за квадрат требует точной проверки.
    return std::ranges::all_of(parts_, [&](const Part& part) {
        const double room = half_size_m - part.radius;
        return std::abs(part.center.x - center.x) <= room && std::abs(part.center.y - center.y) <= room;
    });
}

OccupiedArea OccupiedArea::with_position_error(double radius_m) const & {
    return OccupiedArea(*this).with_position_error(radius_m);
}

OccupiedArea OccupiedArea::with_position_error(double radius_m) && {
    if (radius_m > 0) {
        for (auto& part : parts_) {
            part.radius += radius_m;
            part.padding += radius_m;
        }
    }
    return std::move(*this);
}

void OccupiedArea::append(OccupiedArea other) {
    if (other.empty()) return;
    clearance_ = empty() ? other.clearance_ : std::min(clearance_, other.clearance_);
    parts_.insert(parts_.end(), std::make_move_iterator(other.parts_.begin()),
                  std::make_move_iterator(other.parts_.end()));
}

} // namespace traffic_planning_core
