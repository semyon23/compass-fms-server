#include "geometry/Polygon.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace traffic_planning_core {
namespace {

bool nonnegative(double value) {
    return std::isfinite(value) && value >= 0;
}

bool valid_height(std::optional<double> height) {
    return !height || (nonnegative(*height) && *height > 0);
}

bool valid_load(const LoadFootprint& load) {
    const auto& pose = load.placement;
    return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
           std::isfinite(pose.heading_rad) && valid_height(load.top_height_m) &&
           geometry::simple_polygon(load.contour);
}

} // namespace

bool valid_profile(const GeometryProfile& profile) {
    const auto& margins = profile.margins;
    return !profile.id.empty() && !profile.body.empty() && valid_height(profile.height_m) &&
           nonnegative(margins.position_m) && nonnegative(margins.deviation_m) &&
           nonnegative(margins.clearance_m) && nonnegative(margins.heading_rad) &&
           margins.heading_rad <= std::numbers::pi &&
           std::ranges::all_of(profile.body, geometry::simple_polygon) &&
           std::ranges::all_of(profile.possible_loads, valid_load);
}

std::expected<Footprint, GeometryError> make_footprint(const GeometryProfile& profile,
                                                       const GeometryState& state) {
    if (profile.id != state.profile_id || !valid_profile(profile)) {
        return std::unexpected(GeometryError::InvalidProfile);
    }
    if (!state.heading_rad || !std::isfinite(*state.heading_rad) ||
        (state.device_height_m && !nonnegative(*state.device_height_m))) {
        return std::unexpected(GeometryError::InvalidPose);
    }
    if (!state.loads && profile.possible_loads.empty()) return std::unexpected(GeometryError::UnknownLoad);

    Footprint shape;
    shape.physical_ = profile.body;
    shape.can_rotate_ = profile.can_rotate_in_place;
    shape.deviation_ = profile.margins.deviation_m;
    shape.height_ = profile.height_m;
    const auto& observed = state.loads ? *state.loads : profile.possible_loads;
    for (const auto* group : {&observed, &state.pending_loads}) {
        for (const auto& load : *group) {
            if (!valid_load(load)) return std::unexpected(GeometryError::InvalidLoad);
            auto contour = geometry::transform(load.contour, load.placement);
            if (!geometry::simple_polygon(contour)) return std::unexpected(GeometryError::InvalidLoad);
            shape.physical_.push_back(std::move(contour));
            if (shape.height_ && load.top_height_m) shape.height_ = std::max(*shape.height_, *load.top_height_m);
            else shape.height_.reset();
        }
    }
    for (const auto& contour : shape.physical_) {
        for (Point p : contour) shape.radius_ = std::max(shape.radius_, std::hypot(p.x, p.y));
    }
    const auto& margins = profile.margins;
    // Максимальное смещение точки при ошибке курса равно длине хорды.
    const double angular = shape.radius_ * (2 * std::sin(margins.heading_rad / 2));
    shape.clearance_ = margins.clearance_m;
    shape.padding_ = margins.position_m + margins.deviation_m + margins.clearance_m + angular;
    if (!std::isfinite(shape.radius_ + shape.padding_)) return std::unexpected(GeometryError::InvalidProfile);
    return shape;
}

} // namespace traffic_planning_core
