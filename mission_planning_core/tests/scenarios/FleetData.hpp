#pragma once

#include "mission_planning_core/MissionPlanner.hpp"

#include <string>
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

} // namespace test_fleet
