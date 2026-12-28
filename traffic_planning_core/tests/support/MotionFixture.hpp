#pragma once

#include "GeometryFixture.hpp"

namespace traffic_planning_core::test {

inline NetworkDefinition timed_path() {
    return {.nodes = {{"A", {0, 0}}, {"B", {5, 0}}, {"C", {8, 0}}, {"D", {12, 0}}},
            .edges = {{"ab", "A", "B", {}, 1.}, {"bc", "B", "C", {}, 0.5}, {"cd", "C", "D", {}, 1.}}};
}

struct MotionFixture {
    TrafficPlanner planner;
    PlanningEnvironment environment;
    PlanningSnapshot snapshot{{environment.id, 100}, Milliseconds{4000}, {}, {}, {}};
    PlanningState state;

    explicit MotionFixture(NetworkDefinition map = timed_path(), std::size_t base_end = 1)
        : environment(planner.prepare_environment({"plant", 1, 1}, map, {vehicle()}).value()) {
        snapshot.robots.push_back({"R1", map.nodes.front().id, 1, {}, {}, empty_robot()});
        auto& current = snapshot.executions.emplace_back();
        current.id = {environment.id, "R1", "order", "step", 3};
        current.origin = map.nodes.front().id;
        for (const auto& edge : map.edges) current.edges.push_back(edge.id);
        current.base_end = base_end;
        current.max_observation_age = Milliseconds{500};
        current.position_tolerance_m = 0.02;
        current.braking = BrakingProfile{1, 0, Milliseconds{200}, Milliseconds{300}, 0.1};
        current.surroundings.emplace();
        current.observation = MotionObservation{current.id, 10, snapshot.now, 0, current.origin,
                                               {}, {}, 0., MotionStatus::Ready, true, true};
    }

    RobotState& robot() { return snapshot.robots.front(); }
    ExecutionState& execution() { return snapshot.executions.front(); }
    MotionObservation& sample() { return *execution().observation; }
    StopContext& context() { return *execution().surroundings; }

    void on_edge(std::size_t index, Point position, double speed = 1) {
        const auto& edge = environment.network().edges.at(execution().edges.at(index)).edge;
        robot().node_id = edge.from;
        sample().visit = index;
        sample().node_id = edge.from;
        sample().edge_id = edge.id;
        sample().position = position;
        sample().speed_mps = speed;
        sample().status = MotionStatus::Moving;
    }

    auto plan() const { return planner.plan({environment, snapshot, state}); }
    MotionAssessment assess() const { return plan().value().motion.at(0); }
    void accept() {
        const auto result = plan().value();
        state = planner.apply_feedback(state, result, {result.source, ApplicationStatus::Applied}).value();
        ++snapshot.id.sequence;
    }
};

} // namespace traffic_planning_core::test
