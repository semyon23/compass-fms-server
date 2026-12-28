#pragma once

#include "NetworkFixture.hpp"

namespace traffic_planning_core::test {

struct RouteFixture {
    explicit RouteFixture(NetworkDefinition input = two_way_road())
        : environment(prepare(std::move(input)).value()) {}

    TrafficPlanner planner;
    PlanningEnvironment environment;
    PlanningSnapshot snapshot{{environment.id, 72}, {}, {}, {{"R1", "A", 1}}};
    PlanningState state;
    std::optional<std::size_t> limit;

    PlanningRequest request() const { return {environment, snapshot, state, limit}; }

    auto estimate(std::string goal = "B", std::string robot_id = "R1") const {
        return planner.evaluate_route(request(), {"probe", std::move(robot_id), std::move(goal)});
    }

    RobotState& robot() { return snapshot.robots.front(); }
};

} // namespace traffic_planning_core::test
