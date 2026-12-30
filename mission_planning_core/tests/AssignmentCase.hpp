#pragma once

#include "Fleet.hpp"

#include <chrono>
#include <string>
#include <vector>

namespace test_fleet {

struct AssignmentCase {
    AssignmentSnapshot snapshot{{"warehouse", 3, 10}, {}, {}, {}, {}};
    std::vector<PairEstimate> estimates;

    AssignmentCase(int missions, int robots) {
        for (int i = 1; i <= missions; ++i) snapshot.missions.push_back(job("M" + std::to_string(i)));
        for (int i = 1; i <= robots; ++i) snapshot.robots.push_back(ready("R" + std::to_string(i)));
    }

    MissionRequest& mission(int id) { return snapshot.missions.at(id - 1); }

    PairEstimate& route(int mission, int robot, std::chrono::milliseconds time, double meters = 0,
                        std::string arrival = "A") {
        Candidate candidate{"M" + std::to_string(mission), "R" + std::to_string(robot), "source", std::move(arrival)};
        return estimates.emplace_back(snapshot.id, std::move(candidate), ApproachCost{time, meters});
    }

    AssignmentResult solve(const PlanningOptions& options = {}) const {
        return MissionPlanner{}.assign(snapshot, estimates, options).value();
    }
};

inline std::vector<std::string> pairs(const AssignmentResult& result) {
    std::vector<std::string> ids;
    for (const auto& [candidate, cost] : result.assignments)
        ids.push_back(candidate.mission_id + "/" + candidate.robot_id);
    return ids;
}

} // namespace test_fleet
