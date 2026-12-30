#pragma once

#include "TimeBudget.hpp"
#include "estimation/RouteOption.hpp"
#include "mission_planning_core/AssignmentResult.hpp"

#include <span>
#include <utility>

namespace mission_planning_core::assignment {

class AssignmentSolver {
public:
    AssignmentSolver(const SnapshotId& source, TimeBudget budget, AssignmentCheckpoint previous)
        : source_(source), budget_(budget), previous_(std::move(previous)) {}

    // Для каждой допустимой пары передаётся лучший подъезд по текущим оценкам.
    [[nodiscard]] std::vector<estimation::RouteOption>
    solve(std::span<const QueueEntry> queue, std::vector<estimation::RouteOption> routes);

    [[nodiscard]] AssignmentCheckpoint interrupted_search() const { return interrupted_; }

private:
    const SnapshotId& source_;
    TimeBudget budget_;
    AssignmentCheckpoint previous_;
    AssignmentCheckpoint interrupted_;
};

} // namespace mission_planning_core::assignment
