#pragma once

#include "SnapshotFixture.hpp"
#include "planning/MapPlanningContext.hpp"

#include <catch2/catch_test_macros.hpp>

namespace fleet_control::planning::maps_test {

namespace fixture = snapshots::test;
namespace rt = robot::test;
namespace traffic = traffic_planning_core;
namespace mission = mission_planning_core;
using namespace std::chrono_literals;

inline const traffic::EnvironmentId original{"floor", 7, 2};
inline const traffic::EnvironmentId revision{"floor", 7, 3};
inline const traffic::EnvironmentId updated{"floor", 8, 1};

inline traffic::NetworkDefinition roads() {
    return {.nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {8, 0}}},
            .edges = {{"ab", "A", "B", {}, 1.}, {"bc", "B", "C", {}, 1.}},
            .stations = {{"dock", traffic::StationKind::Loading, {-1., 0.}, {"A"}}}};
}

inline auto prepare(traffic::EnvironmentId id, traffic::NetworkDefinition map = roads()) {
    return traffic::TrafficPlanner{}.prepare_environment(std::move(id), std::move(map),
                                                         {fixture::profile().geometry}).value();
}

inline MapPlanningContext& add(PlanningRegistry& registry, const traffic::EnvironmentId& id = original) {
    registry.add(prepare(id)).value();
    return *registry.find(id.map_id);
}

inline snapshots::Change publish(MapPlanningContext& owner, snapshots::LiveState state) {
    return owner.observe(std::move(state), fixture::arrival, fixture::context.state_timeout).value();
}

inline void park(MapPlanningContext& owner) {
    auto state = fixture::reading();
    state.facts.map_id = owner.environment().id.map_id;
    publish(owner, std::move(state));
    owner.set_access("R6", fixture::available()).value();
}

inline snapshots::ConfirmedMove driving(MapPlanningContext& owner) {
    snapshots::Observation sample{fixture::reading(), 1, 1900ms};
    auto move = fixture::drive(sample);
    sample.state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    publish(owner, std::move(sample.state));
    owner.record_move(move).value();
    return move;
}

inline Calculation review(MapPlanningContext& owner) {
    const auto work = owner.begin(fixture::context).value();
    owner.finish(work->assess({256}), fixture::arrival.elapsed).value();
    return work;
}

template<class T>
void fails_with(const MapResult<T>& result, MapFailure reason) {
    REQUIRE_FALSE(result.has_value());
    CHECK(std::get<MapFailure>(result.error().reason) == reason);
}

} // namespace fleet_control::planning::maps_test
