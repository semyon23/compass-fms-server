#include "fleet/PlanningObservations.hpp"
#include "planning/tests/SnapshotFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <google/protobuf/util/time_util.h>

namespace fleet_control::planning::snapshots::test {
namespace {

fms::v1::RobotStatus live_robot() {
    fms::v1::RobotStatus status;
    status.set_robot_id(rt::identity.robot_id);
    *status.mutable_factsheet_received_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(
        rt::identity.factsheet_at.time_since_epoch().count());
    status.set_localized(true);
    status.set_loads_observed(true);
    status.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
    status.set_operating_mode(fms::v1::OPERATING_MODE_AUTOMATIC);
    status.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
    status.mutable_pose()->set_map_id("floor");
    status.set_last_node_id("A");
    *status.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(20900);
    auto* observed = status.mutable_observed_order();
    observed->set_idle(true);
    auto* sample = observed->mutable_sample();
    sample->set_observation_epoch(3);
    *sample->mutable_factsheet_received_at() = status.factsheet_received_at();
    return status;
}

TEST_CASE("Only a live State with a matching passport can seed the Control observation history") {
    auto status = live_robot();
    auto expected = Issue::NoLiveState;
    SECTION("restored from the database") { status.clear_observed_order(); }
    SECTION("legacy stream without a State stamp") { status.mutable_observed_order()->clear_sample(); }
    SECTION("offline") { status.set_connection(fms::v1::CONNECTION_STATE_OFFLINE); }
    SECTION("unlocalized") { status.set_localized(false); }
    SECTION("no reception time") { status.clear_last_state_at(); }
    SECTION("invalid timestamp") {
        status.mutable_last_state_at()->set_nanos(-1);
        expected = Issue::InvalidTime;
    }
    SECTION("passport replaced after this State") {
        status.mutable_factsheet_received_at()->set_seconds(13);
        expected = Issue::WrongProfile;
    }
    SECTION("edge without sequence") {
        status.mutable_observed_order()->mutable_sample()->set_next_edge_id("ab");
        expected = Issue::WrongEdge;
    }
    const auto result = read_live_state("dispatch", profile(), status);
    REQUIRE_FALSE(result.has_value());
    CHECK(std::get<Problem>(result.error()).issue == expected);
}

TEST_CASE("A repeated robot status preserves both Dispatch clocks without inventing a reply") {
    auto status = live_robot();
    status.set_registration_id("reg6");
    auto* sample = status.mutable_observed_order()->mutable_sample();
    sample->set_received_tick_us(900);
    sample->set_header_id(11);
    const auto state = read_live_state("dispatch", profile(), status).value();
    CHECK(state.stamp.dispatch_tick_us == 900);
    CHECK(state.stamp.registration == "reg6");
    CHECK_FALSE(order_timing("dispatch", status));
    auto* order = status.mutable_order_timing();
    order->set_observation_epoch(3);
    order->set_mission_id("M");
    order->set_order_id("M-step");
    order->set_queued_tick_us(1000);
    *order->mutable_queued_at() = status.last_state_at();
    const auto sent = order_timing("dispatch", status);
    REQUIRE(sent);
    CHECK_FALSE(sent->ack_at);
    order->set_header_id(12);
    order->set_acknowledged_tick_us(1200);
    *order->mutable_acknowledged_at() = status.last_state_at();
    CHECK_FALSE(order_timing("dispatch", status)->ack_us);
    sample->set_header_id(12);
    CHECK(order_timing("dispatch", status)->ack_us == 1200);
    sample->set_observation_epoch(4);
    CHECK_FALSE(order_timing("dispatch", status));
}

TEST_CASE("State power distinguishes missing, zero, invalid and charging with passport thresholds") {
    auto status = live_robot();
    CHECK_FALSE(read_live_state("dispatch", profile(), status).value().facts.charge_percent);
    status.mutable_power()->set_state_of_charge(0.);
    status.mutable_power()->set_charging(true);
    const auto sample = read_live_state("dispatch", profile(), status).value();
    CHECK(sample.facts.charge_percent == 0.);
    CHECK(sample.facts.charging);
    CHECK(sample.facts.charging_limits == profile().charging);
    status.mutable_power()->set_state_of_charge(101.);
    CHECK_FALSE(read_live_state("dispatch", profile(), status));
}

TEST_CASE("The wire sample preserves header zero, reception time and optional velocity components") {
    auto status = live_robot();
    auto* observed = status.mutable_observed_order();
    observed->set_idle(false);
    observed->set_order_id("M-s0");
    observed->set_update_id(3);
    observed->set_node_sequence(4);
    auto* sample = observed->mutable_sample();
    sample->set_new_base_request(true);
    sample->set_route_pending(true);
    sample->set_next_edge_id("ac");
    sample->set_next_edge_sequence(5);
    sample->set_vx(-3.);
    const auto partial = read_live_state("dispatch", profile(), status).value();
    CHECK(partial.facts.driving);
    CHECK_FALSE(partial.facts.speed_mps);
    CHECK_FALSE(partial.facts.angular_speed);
    sample->set_vy(4.);
    sample->set_omega(0.);
    fms::v1::RobotStatus received;
    REQUIRE(received.ParseFromString(status.SerializeAsString()));
    const auto live = read_live_state("dispatch", profile(), received).value();
    CHECK(live.stamp.header_id == 0);
    CHECK(live.facts.node_sequence == 4);
    CHECK(live.facts.route_pending);
    CHECK(live.facts.order_update == 3);
    CHECK(live.facts.next_edge == ReleasedEdge{"ac", 5});
    CHECK(live.facts.extension_requested);
    CHECK(live.facts.speed_mps == 5.);
    CHECK(live.facts.angular_speed == 0.);
    CHECK_FALSE(live.facts.interrupted);
    ObservationHistory history{"R6", {"dispatch", 3}};
    const ClockSample now{WallTime{21s}, 2s};
    REQUIRE(history.accept(live, now, 500ms).value() == Change::Updated);
    CHECK(history.latest()->observed_at == 1900ms);
}

TEST_CASE("Dispatch safety and operating conditions remain visible to the snapshot builder") {
    auto status = live_robot();
    SECTION("pause") { status.set_paused(true); }
    SECTION("mode") { status.set_operating_mode(fms::v1::OPERATING_MODE_MANUAL); }
    SECTION("emergency stop") { status.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_MANUAL); }
    SECTION("field violation") { status.mutable_safety()->set_field_violation(true); }
    SECTION("critical error") { status.add_errors()->set_level(fms::v1::ERROR_LEVEL_CRITICAL); }
    const auto live = read_live_state("dispatch", profile(), status);
    REQUIRE(live.has_value());
    CHECK(live->facts.interrupted);
}

struct RunningMove {
    IssuedMove issued;
    fms::v1::MissionStatus status;

    RunningMove() {
        issued.route.id = {{"floor", 7, 2}, "R6", "M-s0-a2", "s0", 7};
        issued.route.origin = "A";
        issued.route.edges = {"ab", "ba", "ac"};
        issued.route.base_end = 2;
        issued.mission_id = "M";
        issued.order_update = 3;
        issued.attempt = 2;
        status.set_robot_id("R6");
        status.set_mission_id("M");
        status.set_state(fms::v1::MISSION_STATE_RUNNING);
        status.set_current_node_id("s0");
        auto* step = status.add_steps();
        step->set_node_id("s0");
        step->set_attempts(2);
        step->set_state(fms::v1::STEP_STATE_RUNNING);
        auto* progress = step->mutable_move();
        progress->set_revision(7);
        progress->set_confirmed_revision(7);
        progress->set_released_nodes(3);
        progress->set_total_nodes(4);
        progress->set_last_node_index(2);
        progress->set_last_node_id("A");
        progress->set_waiting_for_release(true);
    }
};

TEST_CASE("A confirmed retry keeps the Control revision separate from the robot order update") {
    RunningMove active;
    const auto result = confirm_move(active.issued, active.status);
    REQUIRE(result.has_value());
    CHECK(result->issued.id.order_id == "M-s0-a2");
    CHECK(result->issued.id.revision == 7);
    CHECK(result->order_update == 3);
    CHECK(result->confirmed_visit == 2);
    CHECK(result->confirmed_node == "A");
    CHECK(result->waiting_for_release);
}

TEST_CASE("An unconfirmed change or a different move cannot confirm progress") {
    RunningMove active;
    auto& status = active.status;
    auto& step = *status.mutable_steps(0);
    auto& progress = *step.mutable_move();
    auto expected = Issue::WrongExecution;
    SECTION("other robot") { status.set_robot_id("R11"); expected = Issue::WrongRobot; }
    SECTION("other mission") { status.set_mission_id("other"); }
    SECTION("paused mission") { status.set_state(fms::v1::MISSION_STATE_PAUSED); }
    SECTION("other step") { status.set_current_node_id("s1"); }
    SECTION("other attempt") { step.set_attempts(1); }
    SECTION("ambiguous step") { *status.add_steps() = step; }
    SECTION("unconfirmed revision") { progress.set_confirmed_revision(6); }
    SECTION("rejected update") { progress.set_update_rejected("rejected"); }
    SECTION("base mismatch") { progress.set_released_nodes(2); expected = Issue::OutsideBase; }
    SECTION("route mismatch") { progress.set_total_nodes(5); expected = Issue::OutsideBase; }
    SECTION("past base") { progress.set_last_node_index(3); expected = Issue::OutsideBase; }
    const auto result = confirm_move(active.issued, status);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().issue == expected);
}

TEST_CASE("Only the request on the matched State reaches the repeated visit in the traffic snapshot") {
    RunningMove active;
    auto status = live_robot();
    status.set_mission_id("M");
    auto* observed = status.mutable_observed_order();
    observed->set_idle(false);
    observed->set_order_id("M-s0-a2");
    observed->mutable_sample()->set_route_pending(true);
    observed->set_update_id(3);
    observed->set_node_sequence(4);
    SECTION("fresh request before the mission status catches up") {
        observed->mutable_sample()->set_new_base_request(true);
    }
    SECTION("older request retained in mission status") {
        active.status.mutable_steps(0)->mutable_move()->set_base_requested(true);
    }
    const auto live = read_live_state(session.dispatch_instance, profile(), status).value();
    ObservationHistory history{"R6", session};
    REQUIRE(history.accept(live, arrival, context.state_timeout).value() == Change::Updated);
    const auto move = confirm_move(active.issued, active.status).value();
    const RobotFrame frame{*history.latest(), available(), move};
    const auto pair = build_snapshots(floor_map(), context, std::span{&frame, 1});
    REQUIRE(pair.has_value());
    const auto& sample = *pair->traffic.executions.front().observation;
    CHECK(sample.visit == 2);
    CHECK(sample.extension_requested == observed->sample().new_base_request());
    CHECK(pair->assignments.robots.front().availability == mission::Availability::Busy);
}

} // namespace
} // namespace fleet_control::planning::snapshots::test
