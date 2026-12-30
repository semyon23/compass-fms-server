#pragma once

#include "scenarios/FleetData.hpp"

#include <catch2/catch_test_macros.hpp>

namespace test_fleet {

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
