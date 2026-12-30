#include "mission_planning_core/Compatibility.hpp"

#include <cmath>

namespace mission_planning_core {

MassCheck Load::check_mass(std::optional<double> limit_kg) const {
    const auto invalid = [](std::optional<double> kg) {
        return kg && (!std::isfinite(*kg) || *kg < 0);
    };
    if (invalid(mass_kg) || invalid(limit_kg)) return MassCheck::InvalidValue;
    if (!mass_kg) return MassCheck::MissingMass;
    if (!limit_kg) return MassCheck::NoLimit;
    return *mass_kg <= *limit_kg ? MassCheck::WithinLimit : MassCheck::ExceedsLimit;
}

} // namespace mission_planning_core
