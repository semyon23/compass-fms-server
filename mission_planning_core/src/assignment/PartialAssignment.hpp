#pragma once

#include "estimation/EstimateSelector.hpp"

namespace mission_planning_core::assignment {

struct AssignmentGroup {
    std::vector<QueueEntry> queue;
    bool missing_initial{};
};

// Группа может быть опубликована только целиком, после проверки всех выбранных подъездов.
[[nodiscard]] std::vector<AssignmentGroup>
independent_groups(const AssignmentSnapshot& snapshot, std::span<const QueueEntry> queue,
                   const estimation::EstimateBatch& batch, TimeBudget budget);

} // namespace mission_planning_core::assignment
