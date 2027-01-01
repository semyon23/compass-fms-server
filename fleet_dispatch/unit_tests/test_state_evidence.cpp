#include <catch2/catch_test_macros.hpp>

#include "../include/RobotStatusBuilder.hpp"
#include "../include/ChargingStop.hpp"
#include "../include/OperatorEvidence.hpp"

TEST_CASE("Dispatch records the first matching State after enqueueing an order update", "[metrics]") {
    fms::v1::RobotStatus status;
    status.mutable_last_state_at()->set_seconds(1234);
    auto* timing = status.mutable_order_timing();
    timing->set_order_id("M-1");
    timing->set_update_id(5);
    timing->set_observation_epoch(3);
    timing->mutable_queued_at()->set_seconds(1233);
    timing->set_queued_tick_us(1000);
    auto* observed = status.mutable_observed_order();
    observed->set_order_id("M-1");
    observed->set_update_id(5);
    auto* state = observed->mutable_sample();
    state->set_observation_epoch(3);
    state->set_received_tick_us(1250);
    state->set_header_id(15);
    auto other = status;
    SECTION("old version") { other.mutable_observed_order()->set_update_id(4); }
    SECTION("newer version") { other.mutable_observed_order()->set_update_id(6); }
    SECTION("wrong order") { other.mutable_observed_order()->set_order_id("M-2"); }
    SECTION("reconnection") { other.mutable_observed_order()->mutable_sample()->set_observation_epoch(4); }
    SECTION("earlier State") { other.mutable_observed_order()->mutable_sample()->set_received_tick_us(999); }
    record_order_ack(other);
    CHECK_FALSE(other.order_timing().has_acknowledged_at());
    record_order_ack(status);
    state->set_received_tick_us(3000);
    state->set_header_id(16);
    record_order_ack(status);
    REQUIRE(timing->has_acknowledged_at());
    CHECK(timing->header_id() == 15);
    CHECK(timing->acknowledged_tick_us() == 1250);
}

TEST_CASE("A charging stop result needs the exact action and State from the sending session", "[charging]") {
    fms::v1::RobotStatus status;
    status.mutable_power()->set_charging(true);
    status.mutable_last_state_at()->set_seconds(1234);
    auto* sample = status.mutable_observed_order()->mutable_sample();
    sample->set_header_id(21);
    sample->set_observation_epoch(3);
    auto* stop = status.mutable_charging_stop();
    stop->set_observation_epoch(3);
    stop->set_action_id("stop-1");
    vda5050::ActionState action;
    action.action_id = "stop-1";
    action.action_type = "stopCharging";
    action.action_status = vda5050::ActionStatus::Finished;

    SECTION("late State") { CHECK_FALSE(record_charging_stop(action, 20, status)); }
    SECTION("another session") {
        sample->set_observation_epoch(4);
        CHECK_FALSE(record_charging_stop(action, 21, status));
    }
    SECTION("another action") {
        action.action_id = "stop-2";
        CHECK_FALSE(record_charging_stop(action, 21, status));
    }
    SECTION("failure is terminal and does not change power telemetry") {
        action.action_status = vda5050::ActionStatus::Failed;
        REQUIRE(record_charging_stop(action, 21, status));
        CHECK(stop->observed_at().seconds() == 1234);
        action.action_status = vda5050::ActionStatus::Finished;
        CHECK_FALSE(record_charging_stop(action, 21, status));
        CHECK(stop->result() == fms::v1::ACTION_STATUS_FAILED);
    }
    SECTION("completion is independent of power telemetry") {
        REQUIRE(record_charging_stop(action, 21, status));
        CHECK(stop->result() == fms::v1::ACTION_STATUS_FINISHED);
    }
    CHECK(status.power().charging());
}

TEST_CASE("Operator dispatch fences the observation, order and Dispatch instance", "[operator]") {
    fms::dispatch::v1::OperatorContext context;
    context.set_command_id("op-first");
    context.set_dispatch_instance("one");
    context.set_header_id(0);
    context.set_observation_epoch(4);
    fms::v1::RobotStatus state;
    auto* sample = state.mutable_observed_order()->mutable_sample();
    sample->set_observation_epoch(4);
    REQUIRE(operator_evidence::current(context, state, "one", true));
    CHECK_FALSE(operator_evidence::current(context, state, "two", true));
    SECTION("second outage") { sample->set_observation_epoch(5); }
    SECTION("new assignment") { state.set_mission_id("M"); }
    SECTION("newer status") { sample->set_header_id(1); }
    SECTION("missing header") { context.clear_header_id(); }
    CHECK_FALSE(operator_evidence::current(context, state, "one", true));
}

TEST_CASE("Only unambiguous instant action evidence can confirm an operator command", "[operator]") {
    vda5050::State state;
    auto& reply = state.instant_action_states.emplace_back();
    reply.action_id = "op-first";
    reply.action_type = "startPause";
    REQUIRE(operator_evidence::matches(state, reply, "startPause"));
    CHECK_FALSE(operator_evidence::matches(state, reply, "stopPause"));
    auto other = reply;
    other.action_id = "op-second";
    CHECK_FALSE(operator_evidence::matches(state, other, "startPause"));
    state.instant_action_states.push_back(state.instant_action_states.front());
    CHECK_FALSE(operator_evidence::matches(state, state.instant_action_states.front(), "startPause"));
}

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
