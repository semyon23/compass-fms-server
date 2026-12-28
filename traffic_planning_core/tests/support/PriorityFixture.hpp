#pragma once

#include "PbsFixture.hpp"

namespace traffic_planning_core::test {

inline PassageKey west() { return {"move-R1", {"R1", 1, true, "we"}}; }
inline PassageKey south() { return {"move-R2", {"R2", 1, true, "sn"}}; }

inline SippFixture contest() {
    auto fleet = pbs_crossing();
    fleet.snapshot.movements[1].priority = MissionPriority::High;
    return fleet;
}

inline auto compare_queue(const SippFixture& fleet, std::optional<std::size_t> limit = 2,
                          std::size_t branches = 128) {
    return fleet.planner.plan({fleet.environment, fleet.snapshot, fleet.state, {},
                               GroupSearchOptions{branches, Milliseconds{1000}, limit}});
}

inline GroupProposal crossing_order(const SippFixture& fleet, std::optional<std::size_t> limit = 2,
                                    std::size_t branches = 128) {
    return compare_queue(fleet, limit, branches).value().proposals.at(0);
}

inline void next_cycle(SippFixture& fleet, Milliseconds elapsed = Milliseconds{10}) {
    ++fleet.snapshot.id.sequence;
    fleet.snapshot.now += elapsed;
    for (auto& execution : fleet.snapshot.executions) {
        auto& sample = *execution.observation;
        ++sample.sequence;
        sample.observed_at = fleet.snapshot.now;
    }
}

inline void apply_cycle(SippFixture& fleet, std::vector<PassageReceipt> events = {},
                        std::vector<PassageKey> finished = {}) {
    const auto plan = compare_queue(fleet).value();
    const ExecutionFeedback accepted{plan.source, ApplicationStatus::Applied, std::move(events), std::move(finished)};
    fleet.state = fleet.planner.apply_feedback(fleet.state, plan, accepted).value();
    next_cycle(fleet);
}

} // namespace traffic_planning_core::test
