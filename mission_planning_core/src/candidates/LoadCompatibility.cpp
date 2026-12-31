#include "LoadCompatibility.hpp"

#include <algorithm>
#include <cmath>

namespace mission_planning_core::candidates {
namespace {

using Reason = ExclusionReason;

bool valid(std::optional<double> value) {
    return !value || (std::isfinite(*value) && *value >= 0);
}

bool valid(const Dimensions& d) {
    return valid(d.length_m) && valid(d.width_m) && valid(d.height_m);
}

bool within(std::optional<double> value, std::optional<double> low, std::optional<double> high) {
    if (!valid(value) || !valid(low) || !valid(high) || (low && high && *low > *high)) return false;
    return !value || ((!low || *value >= *low) && (!high || *value <= *high));
}

std::optional<Reason> profile_denial(const LoadProfile& profile, const Load& load,
                                     std::string_view position, const StationRequirements& station) {
    if (!profile.positions.empty() && !std::ranges::contains(profile.positions, position))
        return Reason::PositionUnavailable;
    const auto mass = load.check_mass(profile.max_mass_kg);
    if (mass == MassCheck::InvalidValue) return Reason::InvalidLoadData;
    if (mass == MassCheck::ExceedsLimit) return Reason::ProfileMassLimit;
    if (profile.dimensions && !valid(*profile.dimensions)) return Reason::InvalidLoadData;
    if (load.dimensions && profile.dimensions) {
        const auto& actual = *load.dimensions;
        const auto& limit = *profile.dimensions;
        if (actual.length_m > limit.length_m || actual.width_m > limit.width_m ||
            (actual.height_m && limit.height_m && *actual.height_m > *limit.height_m))
            return Reason::LoadDimensions;
    }
    if (!within(station.transfer_height_m, profile.min_height_m, profile.max_height_m) ||
        !within(station.transfer_depth_m, profile.min_depth_m, profile.max_depth_m))
        return Reason::HandlingRange;
    return {};
}

} // namespace

std::optional<ExclusionReason> load_denial(const Load& load, std::string_view position,
                                           const RobotCapabilities& robot,
                                           const StationRequirements& station) {
    if (load.dimensions && !valid(*load.dimensions)) return Reason::InvalidLoadData;
    if (!valid(station.transfer_height_m) || !valid(station.transfer_depth_m))
        return Reason::InvalidLoadData;
    if (!station.allowed_load_types.empty() && !std::ranges::contains(station.allowed_load_types, load.load_type))
        return Reason::UnsupportedLoadType;
    const auto mass = load.check_mass(station.max_load_mass_kg);
    if (mass == MassCheck::InvalidValue) return Reason::InvalidLoadData;
    if (mass == MassCheck::ExceedsLimit) return Reason::StationMassLimit;

    if (robot.load_profiles.empty()) return {};
    // Один профиль должен удовлетворять всем условиям одновременно.
    Reason failure = Reason::UnsupportedLoadType;
    for (const auto& profile : robot.load_profiles) {
        if (profile.load_type != load.load_type) continue;
        const auto denied = profile_denial(profile, load, position, station);
        if (!denied) return {};
        if (failure == Reason::UnsupportedLoadType || *denied != Reason::PositionUnavailable)
            failure = *denied;
    }
    return failure;
}

} // namespace mission_planning_core::candidates
