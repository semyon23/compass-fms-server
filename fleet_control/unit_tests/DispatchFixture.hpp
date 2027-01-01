#pragma once

#include "fleet/DispatchCommands.hpp"
#include "planning/tests/AssignmentFixture.hpp"

#include <utility>

namespace fleet_control::planning::assignment_test::dispatch_fixture {

namespace wire = fms::dispatch::v1;

inline MapPlanningContext& to_c(PlanningRegistry& registry, bool detour = false) {
    auto network = roads();
    if (detour) {
        network.nodes.push_back({"D", {4, 4}});
        network.edges.push_back({"bd", "B", "D", {}, 1.});
        network.edges.push_back({"dc", "D", "C", {{8, 4}}, .6});
    }
    registry.add(prepare(original, std::move(network))).value();
    auto& map = *registry.find("floor");
    park(map);
    map.set_queue({{request("M", "C")}, {}});
    bind_selected(map);
    return map;
}

inline std::shared_ptr<const dispatch::Offers> calculate(MapPlanningContext& map) {
    auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    auto offers = map.command_offers();
    REQUIRE(offers);
    REQUIRE(offers->commands.contains("R6"));
    return offers;
}

// Заказ уже идёт. В Dispatch ревизия шага равна 7, в State orderUpdateId равен 3.
inline wire::GetMissionResponse running(MapPlanningContext& map, bool at_boundary = false) {
    snapshots::Observation sample{fixture::reading(11), 2, 1900ms};
    auto move = fixture::drive(sample);
    move.issued.edges = {"ab", "bc"};
    move.issued.issued_speed_limits_mps = {.75};
    auto& facts = sample.state.facts;
    if (at_boundary) {
        move.confirmed_visit = 1;
        move.confirmed_node = facts.node_id = "B";
        facts.node_sequence = 2;
        facts.position.x = 4.;
        move.waiting_for_release = true;
        move.issued.surroundings->first_blocked_edge = 1;
    } else {
        facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
        facts.driving = true;
    }
    publish(map, sample.state);
    map.record_move(move).value();

    wire::GetMissionResponse response;
    response.set_instance_id("dispatch-1");
    response.set_add_attempt(0);
    auto* mission = response.mutable_mission();
    mission->set_mission_id("M");
    mission->set_robot_id("R6");
    auto* step = mission->add_nodes();
    step->set_id("s0");
    auto* route = step->mutable_move();
    route->set_released_nodes(2);
    for (const auto* id : {"A", "B", "C"}) {
        auto* point = route->add_nodes();
        point->set_node_id(id);
        point->set_map_id("floor");
        point->set_x(map.environment().network().nodes.at(id).point.position.x);
    }
    route->add_edges()->set_edge_id("ab");
    route->mutable_edges(0)->set_maximum_speed(.75);
    route->add_edges()->set_edge_id("bc");
    route->mutable_edges(1)->set_maximum_speed(1.);
    auto* status = response.mutable_status();
    status->set_robot_id("R6");
    status->set_mission_id("M");
    status->set_state(fms::v1::MISSION_STATE_RUNNING);
    status->set_current_node_id("s0");
    auto* active = status->add_steps();
    active->set_node_id("s0");
    active->set_state(fms::v1::STEP_STATE_RUNNING);
    active->set_attempts(1);
    auto* progress = active->mutable_move();
    progress->set_revision(7);
    progress->set_confirmed_revision(7);
    progress->set_last_node_index(move.confirmed_visit);
    progress->set_last_node_id(move.confirmed_node);
    progress->set_waiting_for_release(at_boundary);
    progress->set_released_nodes(2);
    progress->set_total_nodes(3);
    return response;
}

inline void mark_started(fms::v1::MissionStatus& status) {
    status.mutable_started_at()->set_seconds(10);
    status.mutable_steps(0)->mutable_started_at()->set_seconds(11);
}

inline wire::AddMissionResponse admitted() {
    wire::AddMissionResponse response;
    auto& status = *response.mutable_status();
    status.set_mission_id("M");
    status.set_robot_id("R6");
    status.set_state(fms::v1::MISSION_STATE_RUNNING);
    status.set_current_node_id("s0");
    auto* step = status.add_steps();
    step->set_node_id("s0");
    step->set_state(fms::v1::STEP_STATE_RUNNING);
    step->set_attempts(1);
    mark_started(status);
    return response;
}

inline void robot_state(MapPlanningContext& map, snapshots::LiveState state) {
    ++state.stamp.header_id;
    const auto at = fixture::arrival.wall + 10ms;
    state.stamp.received_at = at;
    map.observe(std::move(state), {at, 2010ms}, 500ms).value();
}

} // namespace fleet_control::planning::assignment_test::dispatch_fixture
