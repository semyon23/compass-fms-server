#pragma once

#include "MapFixture.hpp"

#include <algorithm>
#include <chrono>
#include <vector>

namespace fleet_control::planning::assignment_test {

using namespace maps_test;
using namespace std::chrono_literals;
inline const assignment::Policy policy{60s};

// В сценариях Add A–B и Extend B–C робот гарантирует State ещё на первом ребре длиной 4 м.
inline constexpr traffic::BaseHorizon release_to_b{3., 2., 500ms};

inline mission::MissionRequest request(std::string id, std::string goal, std::optional<std::string> robot = {}) {
    mission::MissionRequest job;
    job.mission_id = std::move(id);
    job.requested_robot_id = std::move(robot);
    job.requirements.steps = {{goal, {{goal, {}}}, {}, {}}};
    job.queued_at = mission::QueueTime{10s};
    return job;
}

inline void place(MapPlanningContext& map, std::string robot, const std::string& node) {
    auto state = fixture::reading();
    state.robot.motion.robot_id = robot;
    state.robot.assignment->robot_id = robot;
    state.facts.map_id = map.environment().id.map_id;
    state.facts.node_id = node;
    state.facts.position = map.environment().network().nodes.at(node).point.position;
    publish(map, std::move(state));
    map.set_access(robot, fixture::available()).value();
}

inline auto frozen() { return std::chrono::steady_clock::time_point{}; }

inline assignment::Review choose(MapPlanningContext& map, assignment::Policy settings = policy) {
    const auto work = map.begin_assignment(fixture::context, settings).value();
    return PlanningCoordinator{}.assign(work, frozen);
}

inline std::vector<mission::Candidate> proposed(const assignment::Review& review) {
    std::vector<mission::Candidate> pairs;
    for (const auto& assignment : review.selection().value().assignments) pairs.push_back(assignment.candidate);
    return pairs;
}

inline void bind_selected(MapPlanningContext& map, std::size_t count = 1) {
    const auto selection = choose(map);
    const auto pairs = proposed(selection);
    REQUIRE(pairs.size() == count);
    REQUIRE(map.apply_assignments(selection, fixture::arrival, pairs).value().bindings.size() == count);
}

inline MapPlanningContext& queued(PlanningRegistry& registry) {
    auto& map = add(registry);
    park(map);
    map.set_queue({{request("M", "B")}, {}});
    return map;
}

inline MapPlanningContext& parallel(PlanningRegistry& registry) {
    traffic::NetworkDefinition network{
        .nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {0, 6}}, {"D", {4, 6}}},
        .edges = {{"ab", "A", "B", {}, 1.}, {"cd", "C", "D", {}, 1.}}
    };
    registry.add(prepare(original, network)).value();
    auto& map = *registry.find(original.map_id);
    place(map, "R6", "A");
    place(map, "R7", "C");
    map.set_queue({{request("M1", "B"), request("M2", "D")}, {}});
    return map;
}

} // namespace fleet_control::planning::assignment_test
