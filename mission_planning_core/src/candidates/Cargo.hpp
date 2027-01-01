#pragma once

#include "TimeBudget.hpp"
#include "mission_planning_core/AssignmentResult.hpp"

#include <optional>
#include <span>
#include <vector>

namespace mission_planning_core::candidates {

using Approaches = std::vector<const Arrival*>;

struct Rejection {
    ExclusionReason reason;
    std::optional<std::size_t> step_index{};
    std::string detail{};
    std::optional<std::size_t> operation_index{};
    std::optional<std::string> position{};
};

// Проверяем, есть ли продолжение с выбранного первого подъезда через все грузовые операции.
[[nodiscard]] std::optional<Rejection>
check_cargo(const RobotSnapshot& robot, const MissionRequirements& mission,
            const Arrival& first, std::span<const Approaches> approaches, TimeBudget budget);

} // namespace mission_planning_core::candidates
