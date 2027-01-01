#include "unit_tests/MissionFixture.hpp"
#include "missions/DispatchStatus.hpp"
#include "missions/MissionLifecycle.hpp"
#include "fms_types.pb.h"

#include <catch2/catch_test_macros.hpp>

namespace {
namespace types = fms::v1;

Mission assigned() {
    Mission job = mission_fixture::request();
    job.robot_id = "R1";
    job.state = "ASSIGNED";
    job.assigned_at_ms = 1100;
    return job;
}

types::MissionStatus running() {
    types::MissionStatus status;
    status.set_mission_id("m1");
    status.set_robot_id("R1");
    status.set_state(types::MISSION_STATE_RUNNING);
    status.mutable_started_at()->set_seconds(2);
    status.set_current_node_id("s0");
    auto& first = *status.add_steps();
    first.set_node_id("s0");
    first.set_attempts(1);
    first.set_state(types::STEP_STATE_RUNNING);
    first.mutable_started_at()->set_seconds(2);
    first.mutable_move()->set_waiting_for_release(true);
    auto& action = *first.add_actions();
    action.set_action_id("lift-1");
    action.set_action_type("lift");
    action.set_status(types::ACTION_STATUS_RUNNING);
    auto& next = *status.add_steps();
    next.set_node_id("s1");
    next.set_state(types::STEP_STATE_PENDING);
    return status;
}

TEST_CASE("Dispatch progress and attempts survive a document round trip without duplicate events") {
    const auto original = assigned();
    const auto status = running();
    const auto first = dispatch_status::project(original, status);
    REQUIRE(first);
    CHECK(first->current_step == 0);
    CHECK(first->step_states[0].attempts == 1);
    CHECK(first->step_states[0].waiting_for_traffic);
    CHECK(first->step_states[0].actions.at(0).at("actionId") == "lift-1");
    const auto stored = mission_json(*first);
    CHECK(stored["stepStates"][0]["attempts"] == 1);
    CHECK_FALSE(stored["stepStates"][1].contains("attempts"));
    const auto restored = mission_from_json(stored);
    const auto again = dispatch_status::project(restored, status);
    REQUIRE(again);
    CHECK(mission_events(&restored, *again, "").empty());
    auto legacy = stored;
    legacy["stepStates"][0].erase("attempts");
    const auto old = mission_from_json(legacy);
    CHECK(mission_events(&old, *again, "").empty());
}

TEST_CASE("A new step attempt repeats action history but an older attempt cannot undo it") {
    auto status = running();
    const auto first = dispatch_status::project(assigned(), status).value();
    status.mutable_steps(0)->set_attempts(2);
    const auto second = dispatch_status::project(first, status).value();
    const auto history = mission_events(&first, second, "");
    REQUIRE(history.size() == 2);
    CHECK(history[0].type == "STEP");
    CHECK(history[1].type == "ACTION");
    CHECK(history[1].details.at("attempts") == 2);
    CHECK_FALSE(dispatch_status::project(second, running()));
}

TEST_CASE("Invalid, missing or foreign Dispatch steps leave the previous document untouched") {
    const auto job = assigned();
    auto status = running();
    SECTION("pending step cannot be current") { status.set_current_node_id("s1"); }
    SECTION("missing attempt") { status.mutable_steps(0)->set_attempts(0); }
    SECTION("foreign robot") { status.set_robot_id("R2"); }
    SECTION("foreign mission") { status.set_mission_id("another"); }
    SECTION("invalid current") { status.set_current_node_id("s-1"); }
    SECTION("overflow") { status.set_current_node_id("s999999999999999999999"); }
    SECTION("partial number") { status.mutable_steps(1)->set_node_id("s1!"); }
    SECTION("duplicate step") { status.mutable_steps(1)->set_node_id("s0"); }
    SECTION("missing step") { status.mutable_steps()->RemoveLast(); }
    SECTION("unspecified state") { status.set_state(types::MISSION_STATE_UNSPECIFIED); }
    SECTION("invalid action") { status.mutable_steps(0)->mutable_actions(0)->clear_action_id(); }
    CHECK_FALSE(dispatch_status::project(job, status));
    CHECK(job.state == "ASSIGNED");
    CHECK(job.step_states.front().actions.empty());
}

TEST_CASE("Only a verified matching command clears an uncertain delivery in the mission trace") {
    auto job = assigned();
    job.trace.command = {{"commandId", "add-1"}, {"outcome", "ORDER_UNKNOWN"}};
    const auto status = running();
    CHECK(dispatch_status::project(job, status)->trace.command.at("outcome") == "ORDER_UNKNOWN");
    CHECK(dispatch_status::project(job, status, "older")->trace.command.at("outcome") == "ORDER_UNKNOWN");
    CHECK(dispatch_status::project(job, status, "add-1")->trace.command.at("outcome") == "ORDER_ACCEPTED");
}

TEST_CASE("A delayed running status cannot reverse cancellation, but a confirmed outcome wins") {
    auto job = assigned();
    REQUIRE(mission_lifecycle::request_cancel(job, 1200) == mission_lifecycle::Cancel::NotifyDispatch);
    auto status = running();
    const auto pending = dispatch_status::project(job, status).value();
    CHECK(pending.state == "CANCELING");
    CHECK(pending.robot_id == "R1");
    status.set_state(types::MISSION_STATE_CANCELED);
    status.mutable_steps(0)->set_state(types::STEP_STATE_CANCELED);
    status.clear_current_node_id();
    status.mutable_finished_at()->set_seconds(3);
    const auto final = dispatch_status::project(pending, status).value();
    CHECK(final.state == "CANCELED");
    CHECK_FALSE(final.step_states[0].waiting_for_traffic);
    CHECK(final.finished_at_ms == 3000);
    CHECK_FALSE(final.current_step);
    CHECK(dispatch_status::matches_final(final, status));
    auto legacy = final;
    legacy.step_states[0].attempts = 0;
    CHECK(dispatch_status::matches_final(legacy, status));
    status.mutable_steps(0)->set_attempts(2);
    CHECK_FALSE(dispatch_status::matches_final(final, status));
}

TEST_CASE("A late status for the previous step cannot move the mission backwards") {
    auto status = running();
    status.mutable_steps(0)->set_state(types::STEP_STATE_COMPLETED);
    status.mutable_steps(1)->set_state(types::STEP_STATE_RUNNING);
    status.mutable_steps(1)->set_attempts(1);
    status.set_current_node_id("s1");
    const auto second = dispatch_status::project(assigned(), status).value();
    CHECK(second.current_step == 1);
    CHECK_FALSE(dispatch_status::project(second, running()));
}

} // namespace
