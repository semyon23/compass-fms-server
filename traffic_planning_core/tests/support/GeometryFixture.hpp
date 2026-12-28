#pragma once

#include "NetworkFixture.hpp"

#include <numbers>

namespace traffic_planning_core::test {

constexpr double quarter_turn_rad = std::numbers::pi / 2;

inline Polygon rectangle(double left, double bottom, double right, double top) {
    return {{left, bottom}, {right, bottom}, {right, top}, {left, top}};
}

inline GeometryProfile vehicle() {
    return {"fork", {rectangle(-0.4, -0.3, 0.4, 0.3)}, {}, 0.6, {}, true};
}

inline LoadFootprint pallet() {
    return {rectangle(-0.6, -0.4, 0.6, 0.4), {{-0.15, 0}, 0}, 1.2};
}

inline GeometryState empty_robot() {
    return {"fork", 0., std::vector<LoadFootprint>{}};
}

inline GeometryState loaded_robot() {
    return {"fork", 0., std::vector{pallet()}};
}

inline NetworkDefinition straight() {
    return {.nodes = {{"A", {0, 0}}, {"B", {4, 0}}}, .edges = {{"ab", "A", "B"}}};
}

inline auto probe(NetworkDefinition input, GeometryState geometry = empty_robot(),
                  GeometryProfile profile = vehicle(), std::string goal = "B") {
    const TrafficPlanner planner;
    const auto env = planner.prepare_environment({"map", 1, 1}, std::move(input), {std::move(profile)}).value();
    const PlanningSnapshot snapshot{{env.id, 1}, {}, {}, {{"robot", "A", 1, {}, {}, std::move(geometry)}}};
    const PlanningState state;
    return planner.evaluate_route({env, snapshot, state}, {"probe", "robot", std::move(goal)});
}

} // namespace traffic_planning_core::test
