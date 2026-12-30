#pragma once

#include "mission_planning_core/AssignmentResult.hpp"

#include <optional>
#include <string_view>

namespace mission_planning_core::candidates {

[[nodiscard]] std::optional<ExclusionReason>
load_denial(const Load& load, std::string_view position, const RobotCapabilities& robot,
            const StationRequirements& station);

} // namespace mission_planning_core::candidates
