#pragma once

#include "ConflictFixture.hpp"

namespace traffic_planning_core::test {

inline void request_move(SippFixture& fleet, std::string id, std::string goal,
                         Milliseconds latest = Milliseconds{60000}) {
    RoutingWindow timing{latest};
    const auto& robots = fleet.snapshot.robots;
    const auto robot = std::ranges::find(robots, id, &RobotState::robot_id);
    if (robot != robots.end() && robot->stationary) timing.idle_surroundings.emplace();
    fleet.snapshot.movements.push_back({"move-" + id, id, std::move(goal), timing});
}

inline SippFixture pbs_crossing() {
    auto fleet = cross_traffic();
    request_move(fleet, "R1", "E");
    request_move(fleet, "R2", "N");
    return fleet;
}

inline auto coordinate(const SippFixture& fleet, std::size_t branches = 128,
                       Milliseconds margin = Milliseconds{1000}, std::optional<std::size_t> expansions = {}) {
    return fleet.planner.plan({fleet.environment, fleet.snapshot, fleet.state, expansions,
                               GroupSearchOptions{branches, margin}});
}

inline GroupProposal proposal(const SippFixture& fleet, std::size_t branches = 128,
                              Milliseconds margin = Milliseconds{1000}) {
    return coordinate(fleet, branches, margin).value().proposals.at(0);
}

inline bool disjoint(const GroupProposal& group) {
    for (auto a = group.routes.begin(); a != group.routes.end(); ++a) {
        for (auto b = std::next(a); b != group.routes.end(); ++b) {
            for (const auto& first : a->second.route.schedule->reservations) {
                for (const auto& second : b->second.route.schedule->reservations) {
                    if (first.interval->overlaps(*second.interval) &&
                        reservations::intersects(first.space, second.space)) return false;
                }
            }
        }
    }
    return true;
}

} // namespace traffic_planning_core::test
