#pragma once

#include "TimeBudget.hpp"
#include "estimation/RouteOption.hpp"
#include "model/AssignmentProblem.hpp"

#include <span>
#include <utility>

namespace mission_planning_core::assignment {

class AssignmentSolver {
public:
    AssignmentSolver(const SnapshotId& source, AssignmentResource resource, TimeBudget budget,
                     AssignmentCheckpoint previous)
        : source_(source), resource_(resource), budget_(budget), previous_(std::move(previous)) {}

    // Для каждой допустимой пары передаётся лучший подъезд по текущим оценкам.
    [[nodiscard]] std::vector<estimation::RouteOption>
    solve(std::span<const QueueEntry> queue, std::vector<estimation::RouteOption> routes);

    [[nodiscard]] AssignmentCheckpoint interrupted_search() const { return interrupted_; }

private:
    const SnapshotId& source_;
    AssignmentResource resource_;
    TimeBudget budget_;
    AssignmentCheckpoint previous_;
    AssignmentCheckpoint interrupted_;
};

} // namespace mission_planning_core::assignment
