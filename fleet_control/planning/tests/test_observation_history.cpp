#include "SnapshotFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <limits>

namespace fleet_control::planning::snapshots::test {

TEST_CASE("A new header refreshes unchanged facts without requesting a new movement calculation") {
    ObservationHistory history{"R6", session};
    REQUIRE(history.accept(reading(0), arrival, 500ms).value() == Change::Updated);
    REQUIRE(history.latest());
    CHECK(history.latest()->sequence == 1);
    CHECK(history.latest()->observed_at == 1900ms);
    auto next = reading(1);
    next.stamp.received_at += 100ms;
    CHECK(history.accept(next, {arrival.wall + 200ms, 2200ms}, 500ms).value() == Change::Refreshed);
    CHECK(history.latest()->sequence == 2);
    CHECK(history.latest()->observed_at == 2s);
}

TEST_CASE("Republishing an accepted status cannot refresh its age or repeat a base request") {
    ObservationHistory history{"R6", session};
    auto state = reading();
    state.facts.extension_requested = true;
    REQUIRE(history.accept(state, arrival, 500ms).value() == Change::Updated);
    state.stamp.received_at += 1s;
    state.facts.extension_requested = false;
    CHECK(history.accept(state, {arrival.wall + 1s, 3s}, 500ms).value() == Change::Duplicate);
    CHECK(history.latest()->sequence == 1);
    CHECK(history.latest()->observed_at == 1900ms);
    CHECK(history.latest()->state.facts.extension_requested);
}

TEST_CASE("A lower header or an earlier Dispatch reception cannot roll the robot back") {
    ObservationHistory history{"R6", session};
    REQUIRE(history.accept(reading(), arrival, 500ms).has_value());
    auto old = reading(11);
    SECTION("header") { old.stamp.header_id = 9; }
    SECTION("reception") { old.stamp.received_at -= 1ms; }
    old.facts.node_id = "B";
    CHECK(history.accept(old, arrival, 500ms).value() == Change::OutOfOrder);
    CHECK(history.latest()->state.facts.node_id == "A");
    CHECK(history.latest()->sequence == 1);
}

TEST_CASE("A fresh observation after a timeout requires review even when the robot has not moved") {
    ObservationHistory history{"R6", session};
    REQUIRE(history.accept(reading(), arrival, 500ms).has_value());
    auto next = reading(11);
    next.stamp.received_at += 1s;
    CHECK(history.accept(next, {arrival.wall + 1s, 3s}, 500ms).value() == Change::Updated);
    CHECK(history.latest()->observed_at == 2900ms);
}

TEST_CASE("The observation counter survives a verified new session with a restarted robot header") {
    ObservationHistory previous{"R6", session};
    REQUIRE(previous.accept(reading(), arrival, 500ms).has_value());
    auto next = reading(0);
    SECTION("new Dispatch") { next.stamp.session.dispatch_instance = "dispatch-2"; }
    SECTION("new robot connection") { ++next.stamp.session.observation_epoch; }
    const auto rejected = previous.accept(next, arrival, 500ms);
    REQUIRE_FALSE(rejected.has_value());
    CHECK(rejected.error().issue == Issue::WrongSession);
    ObservationHistory verified{"R6", next.stamp.session, previous.latest()->sequence};
    CHECK(verified.accept(next, arrival, 500ms).value() == Change::Updated);
    CHECK(verified.latest()->sequence == 2);
}

TEST_CASE("A rejected observation never replaces the last accepted State") {
    ObservationHistory history{"R6", session};
    REQUIRE(history.accept(reading(), arrival, 500ms).has_value());
    auto next = reading(11);
    auto issue = Issue::InvalidState;
    SECTION("wrong robot") {
        next.robot.motion.robot_id = "R11";
        issue = Issue::WrongRobot;
    }
    SECTION("wrong assignment identity") {
        next.robot.assignment->robot_id = "R11";
        issue = Issue::WrongRobot;
    }
    SECTION("future reception") {
        next.stamp.received_at = arrival.wall + 1ms;
        issue = Issue::InvalidTime;
    }
    SECTION("before the monotonic origin") {
        next.stamp.received_at = arrival.wall - 3s;
        issue = Issue::InvalidTime;
    }
    SECTION("missing heading") { next.robot.motion.geometry->heading_rad.reset(); }
    SECTION("invalid position") { next.facts.position.x = std::numeric_limits<double>::quiet_NaN(); }
    SECTION("invalid speed") { next.facts.speed_mps = -1.; }
    const auto result = history.accept(next, arrival, 500ms);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().issue == issue);
    CHECK(history.latest()->state.stamp.header_id == 10);
}

TEST_CASE("Progress, load, operation and a fresh extension request each require review") {
    ObservationHistory history{"R6", session};
    REQUIRE(history.accept(reading(), arrival, 500ms).has_value());
    auto next = reading(11);
    SECTION("same node at another visit") { next.facts.node_sequence = 4; }
    SECTION("load") { next.robot = robot::prepare_robot(profile(), rt::loaded()).value(); }
    SECTION("rotation") { next.robot.motion.geometry->heading_rad = 0.25; }
    SECTION("action") { next.facts.operating = true; }
    SECTION("request") { next.facts.extension_requested = true; }
    CHECK(history.accept(next, arrival, 500ms).value() == Change::Updated);
    CHECK(history.latest()->sequence == 2);
}

} // namespace fleet_control::planning::snapshots::test
