#include "../support/MotionFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("Operations delay departure once and keep arrival distinct from completion", "[motion][time]") {
    MotionFixture fleet;
    fleet.execution().operations = {{"unload", 3, 3s}, {"open", 1, 2s}};
    const auto report = fleet.assess();
    REQUIRE(report.visits.size() == 4);
    CHECK(report.travel_time == 15s);
    CHECK(report.visits[1].arrival_at == 9s);
    CHECK(report.visits[1].departure_at == 11s);
    CHECK(report.arrival_at == 21s);
    CHECK(report.completion_at == 24s);
    CHECK(report.furthest_stop == 1);
    CHECK(report.visits[2].stop == StopReason::Operation);
}

TEST_CASE("An operation in progress uses its confirmed start time", "[motion][time]") {
    MotionFixture fleet(timed_path(), 0);
    fleet.sample().status = MotionStatus::Operating;
    fleet.execution().operations = {{"loading", 0, 5s, 2s}};
    CHECK(fleet.assess().arrival_at == 22s);
    CHECK(fleet.assess().visits.front().departure_at == 7s);
    fleet.accept();
    fleet.snapshot.now += 400ms;
    CHECK(fleet.assess().arrival_at == 22s);
    CHECK(fleet.assess().furthest_stop == 0);
}

TEST_CASE("An unknown or overdue operation does not manufacture a completion time", "[motion][time]") {
    MotionFixture fleet(timed_path(), 0);
    fleet.sample().status = MotionStatus::Operating;
    SECTION("duration unknown") { fleet.execution().operations = {{"load", 0, {}, 2s}}; }
    SECTION("expected completion reached") { fleet.execution().operations = {{"load", 0, 2s, 2s}}; }
    SECTION("overdue") { fleet.execution().operations = {{"load", 0, 1s, 2s}}; }
    SECTION("no matching operation") {}
    const auto report = fleet.assess();
    CHECK(report.travel_time == 15s);
    CHECK(report.visits.front().arrival_at == 4s);
    CHECK_FALSE(report.visits.front().departure_at);
    CHECK_FALSE(report.arrival_at);
    CHECK_FALSE(report.completion_at);
    CHECK(report.furthest_stop == 0);
}

TEST_CASE("An unknown duration at the goal preserves the time to reach it", "[motion][time]") {
    MotionFixture fleet;
    fleet.execution().operations = {{"unload", 3}};
    const auto report = fleet.assess();
    CHECK(report.arrival_at == 19s);
    CHECK_FALSE(report.completion_at);
}

TEST_CASE("Operations attach to the intended visit even if the node repeats", "[motion][time]") {
    auto map = timed_path();
    map.edges[2] = {"cb", "C", "B"};
    MotionFixture fleet(map);
    fleet.execution().operations = {{"collect", 3, 9s}};
    const auto report = fleet.assess();
    CHECK(report.visits[1].departure_at == 9s);
    CHECK(report.arrival_at == 18s);
    CHECK(report.completion_at == 27s);
}

TEST_CASE("Operations must refer to the current or a future visit and start only once", "[motion][time]") {
    MotionFixture fleet;
    auto& operations = fleet.execution().operations;
    SECTION("same ID twice") { operations = {{"load", 1}, {"load", 3}}; }
    SECTION("nonexistent visit") { operations = {{"load", 4}}; }
    SECTION("behind robot") { fleet.on_edge(0, {2, 0}); operations = {{"load", 0}}; }
    SECTION("at a future visit") { operations = {{"load", 1, 2s, 3s}}; }
    SECTION("negative duration") { operations = {{"load", 1, -1ms}}; }
    SECTION("unobserved start") {
        fleet.sample().status = MotionStatus::Operating;
        fleet.sample().observed_at = 3900ms;
        operations = {{"load", 0, 2s, 4s}};
    }
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidExecution));
}

TEST_CASE("Transit density cannot accumulate rounding errors or penalties", "[motion][time]") {
    for (int count : {0, 7, 20, 49}) {
        CAPTURE(count);
        NetworkDefinition map;
        map.nodes.push_back({"A", {0, 0}});
        for (int i = 1; i <= count; ++i) {
            map.nodes.push_back(transit("T" + std::to_string(i), {double(i) / (count + 1), 0}));
        }
        map.nodes.push_back({"B", {1, 0}});
        for (std::size_t i = 1; i < map.nodes.size(); ++i) {
            map.edges.push_back({std::to_string(i), map.nodes[i - 1].id, map.nodes[i].id});
            map.edges.back().cost = 70;
        }
        MotionFixture fleet(map, 0);
        fleet.robot().max_speed_mps = 3;
        const auto report = fleet.assess();
        CHECK(report.travel_time == 333ms);
        CHECK(report.arrival_at == 4333ms);
        CHECK(report.furthest_stop == map.edges.size());
    }
}

TEST_CASE("The remaining sweep checks speed zones at the front and rear of the load", "[motion][time]") {
    auto map = straight();
    map.zones = {{"front", ZoneKind::SpeedLimit, rectangle(4.41, -0.1, 4.5, 0.1), 0.5},
                 {"rear", ZoneKind::SpeedLimit, rectangle(-0.7, -0.1, -0.6, 0.1), 0.25}};
    MotionFixture fleet(map);
    CHECK(fleet.assess().travel_time == 4s);
    fleet.robot().geometry = loaded_robot();
    CHECK(fleet.assess().travel_time == 16s);
    fleet.on_edge(0, {2, 0});
    CHECK(fleet.assess().travel_time == 4s);
    fleet.robot().load_speed_limit_mps = 0.2;
    CHECK(fleet.assess().travel_time == 10s);
}

TEST_CASE("An issued limit stays in effect until the end of its edge", "[motion][time]") {
    MotionFixture fleet;
    fleet.on_edge(0, {2, 0});
    fleet.execution().issued_speed_limits_mps = {0.25};
    CHECK(fleet.assess().travel_time == 22s);
    fleet.execution().issued_speed_limits_mps = {2.};
    CHECK(fleet.assess().travel_time == 13s);
    fleet.execution().issued_speed_limits_mps = {0.};
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidMotionLimits));
    fleet.execution().issued_speed_limits_mps = {0.25, 0.1};
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidMotionLimits));
}

TEST_CASE("Zero length at the confirmed goal needs no driving time", "[motion][time]") {
    MotionFixture fleet(timed_path(), 3);
    fleet.robot().node_id = fleet.sample().node_id = "D";
    fleet.sample().visit = 3;
    const auto report = fleet.assess();
    CHECK(report.travel_time == 0ms);
    CHECK(report.arrival_at == 4s);
    CHECK(report.furthest_stop == 3);
    REQUIRE(report.visits.size() == 1);
    CHECK(report.visits.front().visit == 3);
}

TEST_CASE("Neither a journey nor a scheduled operation can wrap the time scale", "[motion][time]") {
    MotionFixture fleet;
    SECTION("travel") {
        fleet.snapshot.now = Milliseconds::max() - 100ms;
        fleet.sample().observed_at = fleet.snapshot.now;
    }
    SECTION("operation") { fleet.execution().operations = {{"load", 1, Milliseconds::max()}}; }
    CHECK(fleet.plan() == std::unexpected(PlanningError::RouteOutOfRange));
}

} // namespace
} // namespace traffic_planning_core::test
