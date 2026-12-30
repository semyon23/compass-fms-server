#pragma once

#include "estimation/RouteOption.hpp"
#include "mission_planning_core/AssignmentResult.hpp"

#include <span>

namespace mission_planning_core::assignment {

class AssignmentSolver {
public:
    // Для каждой допустимой пары передаётся лучший подъезд по текущим оценкам.
    [[nodiscard]] std::vector<estimation::RouteOption>
    solve(std::span<const QueueEntry> queue, std::span<const estimation::RouteOption> routes) const;
};

} // namespace mission_planning_core::assignment
