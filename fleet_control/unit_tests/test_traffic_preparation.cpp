#include "missions/PassHistory.hpp"
#include "missions/TrafficPreparation.hpp"
#include "missions/TrafficWakeup.hpp"

#include <catch2/catch_test_macros.hpp>
#include <array>
#include <chrono>

namespace {
using namespace traffic;
using namespace std::chrono_literals;

TEST_CASE("A repeated State keeps the original exit deadline", "[traffic-preparation]") {
    using Result = ExitConfirmation::Result;
    const auto start = ExitConfirmation::Clock::time_point{};
    ProtectedRoute owner{"W", "wait/1/0", "map", 7, {1}, {}};
    ProtectedRoute other{"L", "lead/1/0", "map", 7, {2, 3}, {4}};
    PassHistory history;
    history.confirmations.emplace("wait", ExitConfirmation{
        owner.key, other.key, "lead", "L", 3, 5, 1, 7, 0, 2, 19, start + 1s});

    fms::v1::MoveProgress progress;
    progress.set_revision(4);
    progress.set_confirmed_revision(4);
    fms::v1::RobotStatus state;
    state.set_robot_id("L");
    state.set_mission_id("lead");
    state.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
    state.set_operating_mode(fms::v1::OPERATING_MODE_AUTOMATIC);
    state.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
    state.mutable_observed_order()->set_order_id("lead-s0");
    state.mutable_observed_order()->set_update_id(4);

    const auto check = [&](auto delay, unsigned stream = 19, unsigned attempt = 1) {
        const auto hints = history.begin([](const auto&) { return true; });
        REQUIRE(hints.empty());
        const auto& saved = history.confirmations.at("wait");
        CHECK(saved.until == start + 1s);
        return saved.check(start + delay, owner, 3, stream, other, attempt, progress, nullptr, state);
    };
    CHECK(check(0ms) == Result::Pending);
    CHECK(check(999ms) == Result::Pending);
    CHECK(check(1s) == Result::Expired);
    SECTION("another stream") { CHECK(check(200ms, 20) == Result::Replan); }
    SECTION("another attempt") { CHECK(check(200ms, 19, 2) == Result::Replan); }
    SECTION("another step") {
        other.key = "lead/1/1";
        CHECK(check(200ms) == Result::Replan);
    }
}

TEST_CASE("Only the waiting mission owns the confirmation and the deferral",
          "[traffic-preparation]") {
    PassHistory history;
    const JointBoundary here{"wait/1/0", 7, 3};
    history.confirmations["wait"].mission = "lead";
    history.confirmations["lead"].mission = "third";
    CHECK(history.defer_once("wait", here));
    history.expect_approach("wait", {here, 19, "L", "lead/1/0", 5, {}});
    // Лидер завершил миссию. Проверку его последнего State ещё нельзя пропустить.
    const auto waiting = [](const auto& id) { return id == "wait"; };
    const auto previous = history.begin(waiting);
    REQUIRE(previous.size() == 1);
    CHECK(previous.at("wait").owner == here);
    REQUIRE(history.confirmations.size() == 1);
    CHECK(history.confirmations.at("wait").mission == "lead");
    CHECK_FALSE(history.defer_once("wait", here));

    SECTION("the next pass consumes one hint even during a pause") {
        history.pause();
        CHECK(history.begin(waiting).empty());
        CHECK(history.confirmations.empty());
        CHECK_FALSE(history.defer_once("wait", here));
        CHECK(history.defer_once("wait", {"wait/1/1", 7, 3}));
    }
    SECTION("a hint never survives two complete passes") {
        CHECK(history.begin(waiting).empty());
        CHECK_FALSE(history.defer_once("wait", here));
    }
    SECTION("the waiter has finished") {
        CHECK(history.begin([](const auto&) { return false; }).empty());
        CHECK(history.confirmations.empty());
        CHECK(history.defer_once("wait", here));
    }
}

TEST_CASE("The nearest watched deadline survives later requests until wakeup",
          "[traffic-preparation]") {
    const TrafficWakeup::Time start{};
    TrafficWakeup wake;
    CHECK(wake.next(start) == start + 200ms);
    wake.watch("A", start + 1s);
    CHECK(wake.next(start) == start + 200ms);
    wake.watch("B", start + 90ms);
    wake.watch("A", start + 30ms);
    wake.watch("A", start + 150ms);
    CHECK(wake.watches("A"));
    CHECK(wake.watches("B"));
    CHECK_FALSE(wake.watches("C"));
    CHECK(wake.next(start + 10ms) == start + 30ms);
    CHECK(wake.next(start + 60ms) == start + 30ms);
    wake.clear();
    CHECK_FALSE(wake.watches("A"));
    CHECK_FALSE(wake.watches("B"));
    CHECK(wake.next(start + 60ms) == start + 260ms);
}

TEST_CASE("Recovery respects held steps and stops at the first successful reservation",
          "[traffic-preparation]") {
    Mission a{.id = "a", .robot_id = "A"}, b{.id = "b", .robot_id = "B"};
    Mission c{.id = "c", .robot_id = "C"}, d{.id = "d", .robot_id = "D"};
    std::array active{&a, &b, &c, &d};
    TrafficSnapshot::Bases bases;
    bases["A"].key = "a/1/0";
    bases["B"].key = "b/2/0";
    bases["C"].key = "c/1/0";
    std::vector<std::string> tried;
    const auto queue = [&](const Mission& m) {
        tried.push_back(m.id);
        return m.id != "b";
    };
    SECTION("only an exact key blocks recovery") {
        recover_one(active, bases, {"a/1/0", "b/1/0"}, queue);
        CHECK(tried == std::vector<std::string>{"b", "c"});
    }
    SECTION("a missing base still requires the recovery check") {
        recover_one(active, bases, {"a/1/0", "b/2/0", "c/1/0"}, queue);
        CHECK(tried == std::vector<std::string>{"d"});
    }
    SECTION("no candidate can bypass a held key") {
        recover_one(std::span(active).first(3), bases, {"a/1/0", "b/2/0", "c/1/0"}, queue);
        CHECK(tried.empty());
    }
}

} // namespace
