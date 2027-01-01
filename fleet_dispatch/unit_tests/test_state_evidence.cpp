#include <catch2/catch_test_macros.hpp>

#include "../include/RobotStatusBuilder.hpp"
#include "../include/ChargingStop.hpp"

TEST_CASE("A charging stop stays bound to one live robot observation", "[charging]") {
    fms::dispatch::v1::StopChargingRequest request;
    request.set_robot_id("R6");
    request.set_mission_id("charge");
    request.set_expected_instance_id("dispatch");
    request.set_map_id("floor");
    request.set_node_id("C");
    request.set_observation_epoch(2);
    request.set_header_id(0);
    fms::v1::RobotStatus state;
    state.set_robot_id("R6");
    state.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
    state.mutable_pose()->set_map_id("floor");
    state.set_localized(true);
    state.set_last_node_id("C");
    state.mutable_power()->set_charging(true);
    auto* sample = state.mutable_observed_order()->mutable_sample();
    sample->set_observation_epoch(2);
    sample->set_header_id(0);
    REQUIRE(charging::matches(request, state, "dispatch", 2));
    CHECK_FALSE(charging::matches(request, state, "other", 2));
    CHECK_FALSE(charging::matches(request, state, "dispatch", 3));
    SECTION("another job") { state.set_mission_id("work"); }
    SECTION("no charge") { state.mutable_power()->set_charging(false); }
    SECTION("different map") { state.mutable_pose()->set_map_id("another"); }
    SECTION("different node") { state.set_last_node_id("B"); }
    SECTION("moving") { sample->set_vx(.1); }
    SECTION("no header") { request.clear_header_id(); }
    SECTION("newer observation") { sample->set_header_id(1); }
    CHECK_FALSE(charging::matches(request, state, "dispatch", 2));
}

TEST_CASE("Verified State evidence belongs to a single Dispatch observation", "[state-evidence]") {
    vda5050::State state;
    fms::v1::RobotStatus status;
    status.mutable_factsheet_received_at()->set_seconds(12);
    state.header.header_id = 0;
    state.order_id = "M-s0";
    state.order_update_id = 3;
    state.last_node_sequence_id = 4;
    state.new_base_request = true;
    auto& velocity = state.velocity.emplace();
    velocity.vx = 0.;
    velocity.omega = -0.5;
    auto& edge = state.edge_states.emplace_back();
    edge.edge_id = "ac";
    edge.sequence_id = 5;
    edge.released = true;
    state.action_states.emplace_back().action_status = vda5050::ActionStatus::Running;
    fill_observed_order(state, 2, status);
    const auto& order = status.observed_order();
    CHECK_FALSE(order.idle());
    CHECK(order.order_id() == "M-s0");
    CHECK(order.update_id() == 3);
    CHECK(order.node_sequence() == 4);
    REQUIRE(order.has_sample());
    const auto& sample = order.sample();
    CHECK(sample.header_id() == 0);
    CHECK(sample.observation_epoch() == 2);
    CHECK(sample.new_base_request());
    CHECK(sample.route_pending());
    CHECK(sample.next_edge_id() == "ac");
    CHECK(sample.next_edge_sequence() == 5);
    CHECK(sample.factsheet_received_at().seconds() == 12);
    CHECK(sample.has_vx());
    CHECK_FALSE(sample.has_vy());
    CHECK(sample.omega() == -0.5);
    CHECK(sample.action_active());

    state.header.header_id = 1;
    state.new_base_request.reset();
    state.velocity.reset();
    edge.released = false;
    state.action_states.clear();
    status.clear_factsheet_received_at();
    fill_observed_order(state, 3, status);
    const auto& next = status.observed_order().sample();
    CHECK(next.header_id() == 1);
    CHECK(next.observation_epoch() == 3);
    CHECK_FALSE(next.new_base_request());
    CHECK(next.route_pending());
    CHECK(next.next_edge_id().empty());
    CHECK(next.next_edge_sequence() == 0);
    CHECK_FALSE(next.has_factsheet_received_at());
    CHECK_FALSE(next.has_vx());
    CHECK_FALSE(next.has_omega());
    CHECK_FALSE(next.action_active());
}

TEST_CASE("Waiting and active actions have different meanings for Dispatch observations", "[state-evidence]") {
    vda5050::State state;
    fms::v1::RobotStatus status;
    auto& instant = state.instant_action_states.emplace_back();
    instant.action_status = vda5050::ActionStatus::Waiting;
    fill_observed_order(state, 0, status);
    CHECK_FALSE(status.observed_order().idle());
    CHECK_FALSE(status.observed_order().sample().action_active());
    instant.action_status = vda5050::ActionStatus::Running;
    fill_observed_order(state, 0, status);
    CHECK(status.observed_order().sample().action_active());
    instant.action_status = vda5050::ActionStatus::Finished;
    fill_observed_order(state, 0, status);
    CHECK(status.observed_order().idle());
    CHECK_FALSE(status.observed_order().sample().route_pending());
    CHECK_FALSE(status.observed_order().sample().action_active());
    state.zone_action_states.emplace().emplace_back().action_status = vda5050::ActionStatus::Paused;
    fill_observed_order(state, 0, status);
    CHECK(status.observed_order().sample().action_active());
}
