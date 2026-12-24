#include "missions/PassTrace.hpp"
#include "missions/PassReservations.hpp"
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

namespace {
using namespace std::chrono_literals;
using traffic::replay::PassTrace;
using traffic::TrafficWakeup;
using nlohmann::json;

struct RecordedCycle {
    PassTrace trace;
    std::vector<json> rows;
    PassTrace::Time start{1s};
    fms::v1::RobotStatus robot;
    fms::dispatch::v1::MissionStatusUpdate update;

    RecordedCycle() {
        trace.configure("M", [](const auto&) {}, [&](const auto& text) { rows.push_back(json::parse(text)); });
        robot.set_robot_id("R");
        robot.set_last_node_id("X");
        robot.mutable_observed_order()->set_order_id("M-s1");
        robot.mutable_observed_order()->set_update_id(4);
        auto* status = update.mutable_status();
        status->set_robot_id("R");
        status->set_mission_id("M");
        auto* step = status->add_steps();
        step->set_node_id("s1");
        step->set_attempts(2);
        step->mutable_move()->set_revision(4);
        step->mutable_move()->set_confirmed_revision(3);
        step->mutable_move()->set_base_requested(true);
    }
};

TEST_CASE("Only an effective cancellation can wake a pass before the timer", "[traffic-cycle]") {
    RecordedCycle c;
    TrafficWakeup wake;
    wake.watch("R", c.start + 40ms);
    c.trace.arm(c.start, wake.next(c.start));
    // Состояния приходят раздельно. Повторный State не отменяет таймер второй раз.
    c.trace.update(c.update, "dispatch", c.start + 1ms);
    c.trace.robot(c.robot, true, c.start + 2ms);
    c.trace.robot(c.robot, false, c.start + 2ms);
    c.trace.begin(c.start + 3ms);
    c.trace.ready(4, c.start + 3500us);
    c.trace.finish("complete", 1, c.start + 10ms);
    REQUIRE(c.rows.size() == 4);
    for (const auto& row : c.rows) CHECK(row.at("pass") == 1);
    const auto& move = c.rows.at(0).at("status").at("moves").at(0);
    CHECK(move.at("step") == "s1");
    CHECK(move.at("attempt") == 2);
    CHECK(move.at("revision") == 4);
    CHECK(move.at("confirmed") == 3);
    CHECK(move.at("base_request") == true);
    CHECK(c.rows.at(1).at("update") == 4);
    CHECK(c.rows.at(1).at("cancelled") == true);
    CHECK(c.rows.at(2).at("cancelled") == false);
    CHECK(c.rows.at(2).at("input") == 3);
    const auto& pass = c.rows.back();
    CHECK(pass.at("trigger") == "state");
    CHECK(pass.at("due_us") == 1'040'000);
    CHECK(pass.at("inputs") == 3);
    CHECK(pass.at("candidates") == 4);
    CHECK(pass.at("reservations") == 1);
    CHECK(pass.at("start_us") == 1'003'000);
    CHECK(pass.at("ready_us") == 1'003'500);
    CHECK(pass.at("steady_us") == 1'010'000);
    CHECK(c.rows.front().at("steady_us") == 1'001'000);
    CHECK(c.rows.at(1).at("steady_us") == 1'002'000);

    // Причина и готовность прошлого прохода не переносятся в восстановление.
    c.trace.arm(c.start + 10ms, wake.next(c.start + 10ms));
    c.trace.robot(c.robot, false, c.start + 40001us);
    c.trace.begin(c.start + 41ms);
    c.trace.finish("recovery", {}, c.start + 42ms);
    REQUIRE(c.rows.size() == 6);
    CHECK(c.rows.at(4).at("pass") == 2);
    CHECK(c.rows.back().at("pass") == 2);
    CHECK(c.rows.back().at("trigger") == "deadline");
    CHECK(c.rows.back().at("inputs") == 1);
    CHECK(c.rows.back().at("result") == "recovery");
    CHECK_FALSE(c.rows.back().contains("ready_us"));
    CHECK_FALSE(c.rows.back().contains("reservations"));
}

TEST_CASE("An empty cycle and a deadline equal to the periodic wake use the same timer", "[traffic-cycle]") {
    RecordedCycle c;
    TrafficWakeup wake;
    wake.watch("R", c.start + 200ms);
    REQUIRE(wake.next(c.start) == c.start + 200ms);
    c.trace.arm(c.start, wake.next(c.start));
    c.trace.begin(c.start + 202ms);
    c.trace.ready(0, c.start + 203ms);
    c.trace.finish("complete", 0, c.start + 204ms);
    REQUIRE(c.rows.size() == 1);
    CHECK(c.rows.front().at("trigger") == "timer");
    CHECK(c.rows.front().at("inputs") == 0);
    CHECK(c.rows.front().at("candidates") == 0);
    CHECK(c.rows.front().at("reservations") == 0);
}

TEST_CASE("Record both streams in receive order without using the remote time", "[traffic-cycle]") {
    RecordedCycle c;
    c.trace.arm(c.start, c.start + 200ms);
    c.robot.mutable_last_state_at()->set_seconds(900'000);
    c.trace.robot(c.robot, false, c.start + 1ms);
    const auto saved = c.update.status();
    c.update.mutable_status()->set_mission_id("other");
    c.trace.update(c.update, "old", c.start + 2ms);
    auto* snapshot = c.update.mutable_snapshot();
    snapshot->set_instance_id("restart");
    snapshot->add_missions()->set_mission_id("other");
    *snapshot->add_missions() = saved;
    c.trace.update(c.update, "old", c.start + 3ms);
    *c.update.mutable_status() = saved;
    c.trace.update(c.update, "restart", c.start + 4ms);
    c.trace.begin(c.start + 200ms);
    c.trace.finish("fault", {}, c.start + 203ms);
    REQUIRE(c.rows.size() == 4);
    CHECK(c.rows.at(0).at("steady_us") == 1'001'000);
    CHECK(c.rows.at(1).at("type") == "snapshot");
    CHECK(c.rows.at(1).at("instance") == "restart");
    REQUIRE(c.rows.at(1).at("statuses").size() == 1);
    CHECK(c.rows.at(1).at("statuses").front() == c.rows.at(2).at("status"));
    CHECK(c.rows.back().at("inputs") == 3);
    CHECK(c.rows.back().at("trigger") == "timer");
    CHECK(c.rows.back().at("result") == "fault");
}

TEST_CASE("Cycle timing is optional and its writer cannot stop decision recording", "[traffic-cycle]") {
    RecordedCycle c;
    unsigned writes = 0;
    auto fail = [&](const std::string&) { ++writes; throw std::runtime_error("write"); };
    auto record = [&](const auto& text) { c.rows.push_back(json::parse(text)); };
    c.trace.configure("", record, fail);
    c.trace.robot(c.robot, false, c.start);
    CHECK(writes == 0);
    c.trace.configure("M", record, fail);
    c.trace.arm(c.start, c.start + 200ms);
    c.trace.update(c.update, "instance", c.start + 10ms);
    c.trace.begin(c.start + 200ms);
    c.trace.ranked("M", {}, {}, 0, 0);
    c.trace.finish("full", traffic::PassReservations::limit, c.start + 201ms);
    CHECK(writes == 1);
    REQUIRE(c.rows.size() == 1);
    CHECK(c.rows.front().at("type") == "ranked");
    CHECK(c.rows.front().at("pass") == 1);
    CHECK(c.rows.front().contains("steady_us"));
}
} // namespace
