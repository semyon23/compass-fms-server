#include "../support/SippFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture intersection() {
    SippFixture fleet({.nodes = {{"W", {-3, 0}}, {"E", {3, 0}}, {"S", {0, -3}}, {"N", {0, 3}}},
                       .edges = {{"we", "W", "E"}, {"sn", "S", "N"}}});
    fleet.set_path("R1", "W", {"we"}, 0);
    fleet.set_path("R2", "S", {"sn"}, 1);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    return fleet;
}

TEST_CASE("A timed probe uses the same free route costs as static A star", "[sipp][contract]") {
    auto map = timed_path();
    map.edges[0].cost = 7.5;
    map.zones = {{"slow", ZoneKind::SpeedLimit, rectangle(9, -1, 10, 1), 0.25}};
    SippFixture fleet(map);
    const auto fixed = fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state},
                                                     {"static", "R1", "D"}).value();
    const auto route = fleet.probe().value();
    CHECK_FALSE(fixed.schedule);
    CHECK(route.nodes == fixed.nodes);
    CHECK(route.edges == fixed.edges);
    CHECK(route.travel_time == fixed.travel_time);
    CHECK(route.cost_seconds == Catch::Approx(fixed.cost_seconds));
    CHECK(route.penalty_seconds == 7.5);
    REQUIRE(route.schedule);
    CHECK(route.schedule->waiting == 0ms);
    CHECK(route.schedule->visits.back().arrival == 27s);
    CHECK(route.schedule->reservations.size() == 7);
}

TEST_CASE("A crossing with a known exit is conditional and does not change any rights", "[sipp][contract]") {
    auto fleet = intersection();
    fleet.accept();
    const auto before = fleet.state;
    const auto route = fleet.probe("E").value();
    CHECK(route == fleet.probe("E").value());
    REQUIRE(route.schedule);
    CHECK(route.schedule->waiting == 6s);
    CHECK(route.schedule->visits.front().departure == 6s);
    CHECK(route.schedule->visits.back().arrival == 12s);
    REQUIRE_FALSE(route.schedule->dependencies.empty());
    CHECK(route.schedule->dependencies.front().owner == "R2");
    CHECK(route.schedule->dependencies.front().protection == Protection::Committed);
    CHECK(fleet.state.reservations.blocker("R1", route.schedule->reservations.at(1).space));
    CHECK(fleet.state == before);
    CHECK(fleet.plan()->plans.empty());
    CHECK(fleet.assess().furthest_stop == 0);
}

TEST_CASE("Observed early clearance changes the estimate immediately", "[sipp][contract]") {
    auto fleet = intersection();
    fleet.accept();
    fleet.advance(4s);
    auto& leader = *fleet.snapshot.executions.back().observation;
    leader.observed_at = 4s;
    ++leader.sequence;
    leader.status = MotionStatus::Moving;
    leader.edge_id = "sn";
    leader.position = Point{0, 1.5};
    leader.speed_mps = 1.;
    const auto route = fleet.probe("E").value();
    CHECK(route.schedule->dependencies.empty());
    CHECK(route.schedule->waiting == 0ms);
    CHECK(route.schedule->visits.back().arrival == 10s);
}

TEST_CASE("A timeout or a missing extension reply cannot predict an exit from the crossing", "[sipp][contract]") {
    auto fleet = intersection();
    auto& leader = fleet.snapshot.executions.back();
    SECTION("late observation") {
        fleet.accept();
        fleet.advance(30s);
    }
    SECTION("command without a reply") {
        leader.base_end = 0;
        leader.pending_extension = PendingExtension{"send", 1};
    }
    SECTION("operation with unknown completion") {
        leader.operations = {{"op", 0}};
        leader.observation->status = MotionStatus::Operating;
    }
    CHECK(fleet.probe("E") == std::unexpected(PlanningError::RouteBlocked));
}

TEST_CASE("Only the suffix after the issued base is searched and timed", "[sipp][contract]") {
    SippFixture fleet;
    fleet.execution().base_end = 1;
    fleet.on_edge(0, {2, 0});
    fleet.advance(4s);
    fleet.execution().operations = {{"open", 1, 2s}};
    fleet.accept();
    const auto prior = fleet.state;
    const auto route = fleet.probe().value();
    CHECK(route.nodes == std::vector<std::string>{"B", "C", "D"});
    CHECK(route.edges == std::vector<std::string>{"bc", "cd"});
    CHECK(route.schedule->start_visit == 1);
    CHECK(route.schedule->visits.front().arrival == 9s);
    CHECK(route.schedule->visits.back().arrival == 19s);
    CHECK(route.schedule->reservations.front().space.visit == 1);
    CHECK(route.schedule->reservations.back().space.visit == 3);
    CHECK(route.travel_time == 10s);
    CHECK(fleet.state == prior);
    CHECK(fleet.execution().base_end == 1);
}

TEST_CASE("An uncertain starting time or an unfinished command excludes an unverified suffix", "[sipp][contract]") {
    SippFixture fleet;
    SECTION("missing observation") { fleet.execution().observation.reset(); }
    SECTION("command") { fleet.execution().pending_extension = PendingExtension{"send", 1}; }
    SECTION("lost contact") { fleet.sample().connected = false; }
    SECTION("waiting") { fleet.sample().status = MotionStatus::Waiting; }
    SECTION("unknown operation") { fleet.execution().operations = {{"unload", 0}}; }
    SECTION("unknown surroundings") { fleet.execution().surroundings.reset(); }
    CHECK(fleet.probe() == std::unexpected(PlanningError::InsufficientData));
}

TEST_CASE("A timed probe cannot silently delete a mandatory operation beyond base", "[sipp][contract]") {
    SippFixture fleet;
    fleet.execution().operations = {{"pickup", 2}};
    CHECK(fleet.probe() == std::unexpected(PlanningError::UnreconciledExecution));
}

TEST_CASE("A lost robot without a bounded pose is distinct from a permanent obstacle", "[sipp][contract]") {
    auto fleet = intersection();
    fleet.snapshot.executions.back().observation.reset();
    CHECK(fleet.probe("E") == std::unexpected(PlanningError::InsufficientData));
}

TEST_CASE("A new mission at an observed parking position can be probed without an active order", "[sipp][idle]") {
    SippFixture fleet;
    fleet.snapshot.executions.clear();
    fleet.robot().stationary = StationaryObservation{1, 0ms, 1s, {0, 0}};
    CHECK(fleet.probe()->travel_time == 15s);
    const MovementRequest no_context{"probe", "R1", "D", RoutingWindow{20s}};
    CHECK(fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state}, no_context) ==
          std::unexpected(PlanningError::InsufficientData));
    fleet.robot().stationary->position = {2, 2};
    CHECK(fleet.probe() == std::unexpected(PlanningError::InvalidArrival));
    fleet.snapshot.now = 2s;
    CHECK(fleet.probe() == std::unexpected(PlanningError::InsufficientData));
}

TEST_CASE("An observed transit start can continue only immediately and in the original direction", "[sipp][idle]") {
    SippFixture fleet(two_way_road());
    fleet.snapshot.executions.clear();
    fleet.robot().node_id = "M";
    fleet.robot().stationary = StationaryObservation{1, 0ms, 1s, {1, 0}};
    CHECK(fleet.probe("B") == std::unexpected(PlanningError::InvalidArrival));
    fleet.robot().incoming_edge_id = "am";
    const auto route = fleet.probe("B").value();
    CHECK(route.edges == std::vector<std::string>{"mb"});
    CHECK(route.schedule->waiting == 0ms);
    fleet.block_lane("mb", {0ms, 1s});
    CHECK_FALSE(fleet.search("B"));
}

TEST_CASE("Being at the destination needs no edge or waiting", "[sipp][contract]") {
    SippFixture fleet;
    const auto route = fleet.probe("A", 0ms, 0).value();
    CHECK(route.travel_time == 0ms);
    CHECK(route.edges.empty());
    CHECK(route.schedule->visits == std::vector<TimedVisit>{{0ms, {}}});
    REQUIRE(route.schedule->reservations.size() == 1);
    CHECK(route.schedule->reservations.front().interval == TimeWindow{0ms});
}

TEST_CASE("An expired horizon is different from exhausting the shared expansion budget", "[sipp][budget]") {
    SippFixture fleet;
    CHECK(fleet.probe("D", 15s));
    CHECK(fleet.probe("D", 14999ms) == std::unexpected(PlanningError::NoRouteWithinWindow));
    CHECK(fleet.probe("D", 1min, 0) == std::unexpected(PlanningError::SearchLimitReached));
    CHECK(fleet.probe("D", 1min, 4) == std::unexpected(PlanningError::SearchLimitReached));
    CHECK(fleet.probe("D", -1ms) == std::unexpected(PlanningError::InvalidTimeWindow));
    CHECK(fleet.probe("D", Milliseconds::max()) == std::unexpected(PlanningError::InvalidTimeWindow));
    CHECK(fleet.probe("missing") == std::unexpected(PlanningError::UnknownGoal));
}

TEST_CASE("A disconnected destination does not become a timeout", "[sipp][budget]") {
    auto map = timed_path();
    map.nodes.push_back({"isolated", {12, 4}});
    SippFixture fleet(map);
    CHECK(fleet.probe("isolated") == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("Search does not extend an existing base which can no longer be reached", "[sipp][contract]") {
    SippFixture fleet;
    fleet.execution().base_end = 1;
    fleet.context().occupied = {location(2).area};
    CHECK(fleet.probe() == std::unexpected(PlanningError::StartBlocked));
}

TEST_CASE("A closed original edge or an occupied swept area may be bypassed", "[sipp][contract]") {
    SippFixture fleet(detour());
    fleet.execution().edges = {"ab", "bd"};
    SECTION("closed edge") { fleet.context().first_blocked_edge = 0; }
    SECTION("obstacle") { fleet.context().occupied = {location(1.5).area}; }
    SECTION("parked robot") {
        fleet.execution().edges = {"ab", "bd"};
        fleet.add_idle("R2", "B", {3, 0});
    }
    CHECK(fleet.probe()->edges == std::vector<std::string>{"ac", "cd"});
}

TEST_CASE("An active movement request still cannot issue a route through the timed probe", "[sipp][contract]") {
    SippFixture fleet;
    fleet.snapshot.movements.push_back({"live", "R1", "D", RoutingWindow{1min}});
    CHECK(fleet.probe());
    CHECK(fleet.plan() == std::unexpected(PlanningError::RoutingUnavailable));
    CHECK(fleet.state.reservations.robots.empty());
}

} // namespace
} // namespace traffic_planning_core::test
