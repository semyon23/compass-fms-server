#pragma once

#include "mission_planning_core/AssignmentResult.hpp"

#include <span>

namespace mission_planning_core::assignment {

class AssignmentSolver {
public:
    // Для каждой допустимой пары передаётся её лучший проверенный подъезд.
    [[nodiscard]] std::vector<Assignment>
    solve(std::span<const QueueEntry> queue, std::span<const Assignment> routes) const;
};

} // namespace mission_planning_core::assignment
