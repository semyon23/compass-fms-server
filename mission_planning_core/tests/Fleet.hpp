#pragma once

#include "mission_planning_core/MissionPlanner.hpp"

#include <catch2/catch_test_macros.hpp>
#include <utility>

namespace test_fleet {

using namespace mission_planning_core;

inline RobotSnapshot ready(std::string id) {
    RobotSnapshot robot;
    robot.robot_id = std::move(id);
    robot.availability = Availability::Ready;
    robot.allowed_mission_types = {MissionType::Work};
    robot.start_node_id = "start";
    return robot;
}

inline MissionRequest job(std::string id) {
    MissionRequest mission;
    mission.mission_id = std::move(id);
    mission.requirements.steps = {{"source", {{"A", {}}}, {}, {}}};
    return mission;
}

struct Fleet {
    AssignmentSnapshot snapshot{{"warehouse", 10, 8}, {}, {ready("R1")}, {job("M1")}, {}};

    RobotSnapshot& robot() { return snapshot.robots.front(); }
    MissionRequest& mission() { return snapshot.missions.front(); }
    MissionStep& first() { return mission().requirements.steps.front(); }
    StationRequirements& station() { return first().arrivals.front().station; }

    CandidateSet candidates() const {
        return MissionPlanner{}.prepare_candidates(snapshot).value();
    }

    void expect_excluded(ExclusionReason reason) const {
        const auto result = candidates();
        CHECK(result.candidates.empty());
        REQUIRE(result.exclusions.size() == 1);
        CHECK(result.exclusions.front().reason == reason);
    }
};

} // namespace test_fleet
