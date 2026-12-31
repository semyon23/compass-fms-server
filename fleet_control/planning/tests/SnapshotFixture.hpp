#pragma once

#include "RobotFixture.hpp"
#include "planning/PlanningCoordinator.hpp"
#include "planning/snapshots/BuildSnapshots.hpp"

#include <chrono>
#include <utility>
#include <vector>

namespace fleet_control::planning::snapshots::test {

namespace rt = fleet_control::planning::robot::test;
namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;
using namespace std::chrono_literals;

inline const Session session{"dispatch-1", 3};
inline const ClockSample arrival{WallTime{21s}, 2s};
inline const SnapshotContext context{session.dispatch_instance, 42, arrival, 500ms, 0.1, 0.25};

inline const robot::RobotProfile& profile() {
    static const auto value = rt::parse(rt::passport()).value();
    return value;
}

inline LiveState reading(std::uint32_t header = 10) {
    LiveState state;
    state.stamp = {session, header, arrival.wall - 100ms};
    state.facts.map_id = "floor";
    state.facts.node_id = "A";
    state.facts.idle = true;
    state.robot = robot::prepare_robot(profile(), rt::unloaded()).value();
    return state;
}

inline traffic::PlanningEnvironment floor_map(std::vector<traffic::GeometryProfile> profiles = {profile().geometry}) {
    const traffic::NetworkDefinition map{
        .nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {0, 4}}},
        .edges = {{"ab", "A", "B", {}, 1.}, {"ba", "B", "A", {}, 1.}, {"ac", "A", "C", {}, 1.}},
        .stations = {{"dock", traffic::StationKind::Loading, {-1., 0.}, {"A"}}}
    };
    return traffic::TrafficPlanner{}.prepare_environment({"floor", 7, 2}, map, std::move(profiles)).value();
}

inline ConfirmedMove drive(Observation& observation) {
    auto& facts = observation.state.facts;
    facts.idle = false;
    facts.route_pending = true;
    facts.mission_id = "M";
    facts.order_id = "M-s0";
    facts.order_update = 3;
    ConfirmedMove move;
    move.issued.id = {{"floor", 7, 2}, "R6", "M-s0", "s0", 7};
    move.issued.origin = "A";
    move.issued.edges = {"ab"};
    move.issued.base_end = 1;
    move.issued.position_tolerance_m = 0.1;
    move.issued.surroundings.emplace();
    move.mission_id = "M";
    move.order_update = 3;
    move.confirmed_node = "A";
    return move;
}

inline AssignmentAccess available() {
    return {mission::Availability::Ready, {}, {mission::MissionType::Work}};
}

} // namespace fleet_control::planning::snapshots::test
