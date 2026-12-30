#include "QueuePolicy.hpp"

#include <algorithm>
#include <string_view>
#include <tuple>

namespace mission_planning_core::priority {
namespace {

bool waited_long_enough(QueueTime queued_at, QueueTime now, std::chrono::milliseconds threshold) {
    // Даже для двух корректных меток разность может не поместиться в milliseconds.
    return queued_at <= QueueTime::max() - threshold && queued_at + threshold <= now;
}

QueueRank rank_of(const MissionRequest& job, QueueTime now, const PlanningOptions& options) {
    if (job.priority == MissionPriority::Critical) return {QueueTier::Critical, {}};
    if (job.confirmed_skips >= options.protection_after_skips ||
        waited_long_enough(job.queued_at, now, options.protection_after_wait))
        return {QueueTier::Protected, job.queued_at};

    if (job.priority == MissionPriority::High) return {QueueTier::High, {}};
    if (job.priority == MissionPriority::Normal) return {QueueTier::Normal, {}};
    return {QueueTier::Low, {}};
}

struct RankedMission {
    const MissionRequest* job;
    QueueRank rank;
};

} // namespace

std::vector<QueueEntry>
QueuePolicy::order(const AssignmentSnapshot& snapshot, const PlanningOptions& options) const {
    std::vector<RankedMission> ranked;
    ranked.reserve(snapshot.missions.size());
    for (const auto& job : snapshot.missions)
        ranked.push_back({&job, rank_of(job, snapshot.calculation_time, options)});

    // Внутри одного ранга порядок применим только при равных результатах распределения.
    std::ranges::sort(ranked, {}, [](const RankedMission& item) {
        const auto& job = *item.job;
        return std::tuple{item.rank, !job.requested_robot_id, job.queued_at, std::string_view(job.mission_id)};
    });

    std::vector<QueueEntry> result;
    result.reserve(ranked.size());
    for (const auto& item : ranked) result.push_back({item.job->mission_id, item.rank});
    return result;
}

} // namespace mission_planning_core::priority
