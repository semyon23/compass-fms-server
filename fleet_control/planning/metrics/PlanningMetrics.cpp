#include "planning/metrics/PlanningMetrics.hpp"

#include <algorithm>

namespace fleet_control::planning::metrics {
namespace traffic = traffic_planning_core;

Stamp read(const Clock& clock) noexcept {
    try {
        return clock();
    } catch (...) {
        // Отказ источника измерений не должен отменять команду или расчёт.
        return {};
    }
}

std::optional<Duration> elapsed(Stamp begin, Stamp end) {
    if (!begin || !end || *end < *begin) return {};
    return *end - *begin;
}

void SearchMetrics::add(const SearchMetrics& other) {
    base_checks += other.base_checks;
    extension_checks += other.extension_checks;
    groups += other.groups;
    branches += other.branches;
    branch_limits += other.branch_limits;
}

void Proposals::add(const Proposals& other) {
    starts += other.starts;
    extensions += other.extensions;
    remaining_m.merge(other.remaining_m);
}

TrafficReview summarize(const traffic::PlanningResult& result, std::optional<Duration> core_time) {
    TrafficReview review{core_time, {}, {}};
    auto& search = review.search;
    search.base_checks = result.base_checks.size();
    search.groups = result.proposals.size();
    for (const auto& group : result.proposals) {
        search.branches += group.branches;
        if (group.branch_limit_reached) ++search.branch_limits;
    }
    auto report = result.motion.begin();
    for (const auto& plan : result.plans) {
        if (!plan.execution) {
            if (!plan.required.empty()) ++review.proposals.starts;
            continue;
        }
        if (result.base_checks.contains(plan.robot_id)) ++search.extension_checks;
        // На снимке Control исполнения и планы идут в одном порядке. Сверяем ID и при ином порядке.
        if (report == result.motion.end() || report->execution != *plan.execution)
            report = std::ranges::find(result.motion, *plan.execution, &traffic::MotionAssessment::execution);
        if (!plan.required.empty()) {
            ++review.proposals.extensions;
            if (report != result.motion.end() && report->base_review)
                review.proposals.remaining_m.add(report->base_review->remaining_m);
        }
        if (report != result.motion.end()) ++report;
    }
    return review;
}

} // namespace fleet_control::planning::metrics
