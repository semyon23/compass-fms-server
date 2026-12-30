#include "QueuePolicy.hpp"

#include <algorithm>
#include <limits>
#include <set>
#include <string_view>
#include <unordered_set>

namespace mission_planning_core::priority {
namespace {

using Ids = std::unordered_set<std::string_view>;

struct AppliedGroup {
    Ids missions;
    Ids robots;
    std::set<Candidate> unverified;
};

std::expected<AppliedGroup, PlanningError> applied_group(const ConfirmedAssignments& confirmed) {
    AppliedGroup group;
    // Повтор одной и той же записи допустим. Любое другое пересечение неоднозначно.
    for (const auto& pair : confirmed.assignments) {
        if (!group.unverified.insert(pair).second) continue;
        if (!group.missions.insert(pair.mission_id).second || !group.robots.insert(pair.robot_id).second)
            return std::unexpected(PlanningError::InvalidConfirmation);
    }
    return group;
}

std::size_t next_count(std::size_t count) {
    return count == std::numeric_limits<std::size_t>::max() ? count : count + 1;
}

} // namespace

std::expected<QueueReview, PlanningError>
QueuePolicy::review(const AssignmentSnapshot& snapshot, std::span<const Candidate> eligible,
                    std::span<const PairEstimate> estimates, const ConfirmedAssignments& confirmed) const {
    auto group = applied_group(confirmed);
    if (!group) return std::unexpected(group.error());

    Ids skipped;
    for (const auto& estimate : estimates) {
        const auto& pair = estimate.candidate;
        if (!group->robots.contains(pair.robot_id)) continue;
        if (!std::holds_alternative<ApproachCost>(estimate.value)) continue;
        if (!std::ranges::binary_search(eligible, pair)) continue;

        if (group->missions.contains(pair.mission_id)) group->unverified.erase(pair);
        else skipped.insert(pair.mission_id);
    }
    if (!group->unverified.empty()) return std::unexpected(PlanningError::InvalidConfirmation);

    QueueReview review{snapshot.id, {}};
    for (const auto& job : snapshot.missions) {
        if (skipped.contains(job.mission_id))
            review.skips.push_back({job.mission_id, job.queued_at, next_count(job.confirmed_skips)});
    }
    std::ranges::sort(review.skips, {}, &SkipUpdate::mission_id);
    return review;
}

} // namespace mission_planning_core::priority
