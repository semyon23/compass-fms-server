#include "../support/SippFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <memory>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture parked(NetworkDefinition map = timed_path()) {
    SippFixture fleet(std::move(map));
    fleet.snapshot.executions.clear();
    auto& robot = fleet.robot();
    const auto position = fleet.environment.network().nodes.at(robot.node_id).point.position;
    robot.stationary = StationaryObservation{1, fleet.snapshot.now, 1s, position};
    return fleet;
}

auto evaluator(const SippFixture& fleet, const RoutingWindow& window) {
    return fleet.planner.prepare_routes(std::make_shared<const PlanningEnvironment>(fleet.environment),
        std::make_shared<const PlanningSnapshot>(fleet.snapshot), std::make_shared<const PlanningState>(fleet.state),
        window);
}

auto evaluator(const SippFixture& fleet, Milliseconds latest = 60s) {
    return evaluator(fleet, RoutingWindow{latest, StopContext{}});
}

const RouteProbe first{"M1", "R1", "D", "D"};

TEST_CASE("Both route probes allow a long drive with no waiting and respect explicit deadlines", "[assignment]") {
    auto fleet = parked();
    fleet.robot().load_speed_limit_mps = 0.125;
    const std::array probes{first};
    auto fixed = evaluator(fleet, 60s).value();
    auto dynamic = evaluator(fleet, RoutingWindow::for_route(0ms, StopContext{})).value();
    for (auto mode : {ProbeMode::LowerBound, ProbeMode::WithTraffic}) {
        const auto rejected = fixed.evaluate_routes(mode, probes);
        CHECK(rejected.results.at(0).outcome == std::unexpected(PlanningError::NoRouteWithinWindow));
        const auto accepted = dynamic.evaluate_routes(mode, probes);
        CHECK(accepted.results.at(0).outcome.value().time == 96s);
    }
}

TEST_CASE("A route batch reuses only matching reverse searches and includes load speed", "[assignment]") {
    auto fleet = parked();
    fleet.add_idle("R2", "B", {5, 0});
    fleet.add_idle("R3", "C", {8, 0});
    fleet.snapshot.robots.back().load_speed_limit_mps = 0.5;
    const std::array probes{first, RouteProbe{"M2", "R2", "D", "D"}, RouteProbe{"M3", "R3", "D", "D"}};
    auto session = evaluator(fleet).value();
    const auto batch = session.evaluate_routes(ProbeMode::LowerBound, probes);
    CHECK(batch.source == fleet.snapshot.id);
    CHECK(batch.reverse_searches == 2);
    CHECK(batch.timed_searches == 0);
    REQUIRE(batch.results.size() == 3);
    CHECK(batch.results[0].outcome.value().time == 15s);
    CHECK(batch.results[1].outcome.value().time == 10s);
    CHECK(batch.results[2].outcome.value().time == 8s);
    CHECK_FALSE(batch.results[0].outcome->distance_m);
    CHECK(session.evaluate_routes(ProbeMode::LowerBound, probes).reverse_searches == 0);
}

TEST_CASE("Alternative missions remain independent in either order", "[assignment]") {
    const auto fleet = parked();
    auto session = evaluator(fleet).value();
    std::array probes{first, RouteProbe{"M2", "R1", "B", "B"}};
    const auto before = session.evaluate_routes(ProbeMode::WithTraffic, probes);
    std::ranges::reverse(probes);
    const auto after = session.evaluate_routes(ProbeMode::WithTraffic, probes);
    REQUIRE(before.results.size() == 2);
    REQUIRE(after.results.size() == 2);
    CHECK(after.reverse_searches == 0);
    CHECK(before.results[0].outcome.value().time == 15s);
    CHECK(before.results[0].outcome->distance_m == 12.);
    CHECK(after.results[0].outcome.value().time == 5s);
    CHECK(after.results[1].outcome.value().time == before.results[0].outcome->time);
    CHECK(after.results[1].probe == first);
}

TEST_CASE("An assignment optimizes arrival and leaves the single probe's map cost intact", "[assignment]") {
    auto map = detour();
    map.edges.front().cost = 100;
    const auto fleet = parked(map);
    CHECK(fleet.probe().value().length_m == 10.);
    auto session = evaluator(fleet).value();
    const std::array probes{first};
    const auto lower = session.evaluate_routes(ProbeMode::LowerBound, probes);
    const auto timed = session.evaluate_routes(ProbeMode::WithTraffic, probes);
    CHECK(lower.results.at(0).outcome.value().time == 6s);
    CHECK(timed.results.at(0).outcome.value().time == 6s);
    CHECK(timed.results.at(0).outcome->distance_m == 6.);
    CHECK(timed.reverse_searches == 0);
}

TEST_CASE("Static search, SIPP and PBS keep the selected station entrance", "[assignment]") {
    auto map = timed_path();
    map.stations.push_back({"dock", StationKind::Loading, {10, 1}, {"C", "D"}});
    auto fleet = parked(map);
    const PlanningRequest input{fleet.environment, fleet.snapshot, fleet.state, {}, GroupSearchOptions{256}};
    MovementRequest move{"M", "R1", "dock"};
    CHECK(fleet.planner.evaluate_route(input, move).value().nodes.back() == "C");
    move.arrival_node_id = "D";
    CHECK(fleet.planner.evaluate_route(input, move).value().nodes.back() == "D");
    move.timing = RoutingWindow{60s, StopContext{}};
    CHECK(fleet.planner.evaluate_route(input, move).value().nodes.back() == "D");
    fleet.snapshot.movements = {move};
    const auto plan = fleet.planner.plan(input).value();
    REQUIRE(plan.proposals.size() == 1);
    const auto& route = plan.proposals.front().routes.at("R1").route;
    CHECK(route.nodes.back() == "D");
    REQUIRE(route.schedule);
    CHECK(uses(route.schedule->reservations.back().space, StationUse{"dock"}));
    CHECK(plan.plans.empty());

    fleet.add_idle("R2", "D", {12, 0});
    const auto blocked = fleet.planner.plan(input).value();
    REQUIRE(blocked.proposals.size() == 1);
    CHECK_FALSE(blocked.proposals.front().routes.contains("R1"));
}

TEST_CASE("A forbidden entrance cannot fall back to another entrance", "[assignment]") {
    const auto fleet = parked();
    const PlanningRequest input{fleet.environment, fleet.snapshot, fleet.state};
    MovementRequest move{"M", "R1", "D"};
    move.arrival_node_id = "C";
    CHECK(fleet.planner.evaluate_route(input, move) == std::unexpected(PlanningError::DestinationForbidden));
    move.timing = RoutingWindow{60s, StopContext{}};
    CHECK(fleet.planner.evaluate_route(input, move) == std::unexpected(PlanningError::DestinationForbidden));
}

TEST_CASE("The selected approach cannot silently change to a nearer station entrance", "[assignment]") {
    auto map = timed_path();
    map.stations.push_back({"dock", StationKind::Loading, {10, 1}, {"C", "D"}});
    auto session = evaluator(parked(map)).value();
    const std::array probes{RouteProbe{"M", "R1", "dock", "C"}, RouteProbe{"M", "R1", "dock", "D"},
                            RouteProbe{"M", "R1", "dock", "B"}};
    const auto batch = session.evaluate_routes(ProbeMode::WithTraffic, probes);
    CHECK(batch.results.at(0).outcome.value().time == 11s);
    CHECK(batch.results.at(1).outcome.value().time == 15s);
    CHECK(batch.results.at(2).outcome == std::unexpected(PlanningError::DestinationForbidden));
}

TEST_CASE("An occupied station blocks a different approach through the shared station resource", "[assignment]") {
    auto map = timed_path();
    map.stations.push_back({"dock", StationKind::Loading, {10, 1}, {"C", "D"}});
    auto fleet = parked(map);
    fleet.add_idle("R2", "D", {12, 0});
    fleet.snapshot.robots.back().stationary->station_id = "dock";
    auto session = evaluator(fleet).value();
    const std::array probes{RouteProbe{"M", "R1", "dock", "C"}};
    const auto batch = session.evaluate_routes(ProbeMode::WithTraffic, probes);
    CHECK(batch.results.at(0).outcome == std::unexpected(PlanningError::RouteBlocked));
}

TEST_CASE("A crossing includes waiting once and preserves the other robot's issued base", "[assignment]") {
    SippFixture fleet({.nodes = {{"W", {-3, 0}}, {"E", {3, 0}}, {"S", {0, -3}}, {"N", {0, 3}}},
                       .edges = {{"we", "W", "E"}, {"sn", "S", "N"}}});
    fleet.set_path("R2", "S", {"sn"}, 1);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    fleet.snapshot.executions.erase(fleet.snapshot.executions.begin());
    fleet.robot().stationary = StationaryObservation{1, 0ms, 1s, {-3, 0}};
    fleet.accept();
    const auto prior = std::make_shared<const PlanningState>(fleet.state);
    auto session = fleet.planner.prepare_routes(std::make_shared<const PlanningEnvironment>(fleet.environment),
        std::make_shared<const PlanningSnapshot>(fleet.snapshot), prior, {60s, StopContext{}}).value();
    const std::array probes{RouteProbe{"cross", "R1", "E", "E"}};
    const auto lower = session.evaluate_routes(ProbeMode::LowerBound, probes);
    const auto timed = session.evaluate_routes(ProbeMode::WithTraffic, probes);
    CHECK(lower.results.at(0).outcome.value().time == 6s);
    CHECK(timed.results.at(0).outcome.value().time == 12s);
    CHECK(timed.results.at(0).outcome->distance_m == 6.);
    CHECK(*prior == fleet.state);
    CHECK(prior->reservations.robots.at("R2").route->base_end == 1);
    CHECK(prior->reservations.robots.at("R1").committed.empty());
    auto exact = evaluator(fleet, RoutingWindow::for_route(6s, StopContext{})).value();
    auto short_wait = evaluator(fleet, RoutingWindow::for_route(5999ms, StopContext{})).value();
    CHECK(exact.evaluate_routes(ProbeMode::WithTraffic, probes).results.at(0).outcome.value().time == 12s);
    CHECK(short_wait.evaluate_routes(ProbeMode::WithTraffic, probes).results.at(0).outcome ==
          std::unexpected(PlanningError::NoRouteWithinWindow));
}

TEST_CASE("An interrupted reverse search cannot publish incomplete bounds", "[assignment]") {
    auto session = evaluator(parked()).value();
    const std::array probes{first};
    int checks = 0;
    const auto interrupted = session.evaluate_routes(ProbeMode::LowerBound, probes, [&] { return ++checks >= 3; });
    CHECK(interrupted.interrupted);
    CHECK(interrupted.results.empty());
    const auto retry = session.evaluate_routes(ProbeMode::LowerBound, probes);
    CHECK(retry.reverse_searches == 1);
    CHECK(retry.results.at(0).outcome.value().time == 15s);
}

TEST_CASE("A SIPP deadline leaves a probe unfinished without turning it into an unreachable target", "[assignment]") {
    auto session = evaluator(parked()).value();
    const std::array probes{first};
    REQUIRE(session.evaluate_routes(ProbeMode::LowerBound, probes).results.size() == 1);
    int checks = 0;
    const auto interrupted = session.evaluate_routes(ProbeMode::WithTraffic, probes, [&] { return ++checks >= 4; });
    CHECK(interrupted.interrupted);
    CHECK(interrupted.timed_searches == 1);
    CHECK(interrupted.results.empty());
    const auto retry = session.evaluate_routes(ProbeMode::WithTraffic, probes);
    CHECK(retry.results.at(0).outcome.value().time == 15s);
}

TEST_CASE("A batch rejects a different environment revision and an invalid time window", "[assignment]") {
    auto fleet = parked();
    SECTION("other revision") {
        ++fleet.snapshot.id.environment.revision;
        const auto result = evaluator(fleet);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error() == PlanningError::EnvironmentMismatch);
    }
    SECTION("unbounded window") {
        const auto result = evaluator(fleet, Milliseconds::max());
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error() == PlanningError::InvalidTimeWindow);
    }
    SECTION("negative waiting allowance") {
        const auto result = evaluator(fleet, RoutingWindow::for_route(-1ms, StopContext{}));
        REQUIRE_FALSE(result);
        CHECK(result.error() == PlanningError::InvalidTimeWindow);
    }
}

} // namespace
} // namespace traffic_planning_core::test
