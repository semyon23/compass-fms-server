#include "../support/RouteFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <limits>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A route probe is reproducible and never grants motion or updates state", "[routing][contract]") {
    RouteFixture fleet;
    fleet.state.last_applied = SnapshotId{fleet.environment.id, 71};
    fleet.snapshot.movements.push_back({"live", "R1", "B"});
    const auto previous = fleet.state;
    const auto route = fleet.estimate().value();
    CHECK(route.nodes == std::vector<std::string>{"A", "M", "B"});
    CHECK(route.edges == std::vector<std::string>{"am", "mb"});
    CHECK(route.length_m == 3);
    CHECK(route.cost_seconds == 3);
    CHECK(route.travel_time == 3000ms);
    CHECK(fleet.estimate("A").value().edges.empty());
    CHECK(fleet.estimate().value() == route);
    CHECK(fleet.planner.plan(fleet.request()) == std::unexpected(PlanningError::RoutingUnavailable));
    CHECK(fleet.state == previous);
}

TEST_CASE("A probe verifies snapshot versions before resolving the robot", "[routing][contract]") {
    RouteFixture fleet;
    fleet.snapshot.robots.clear();
    SECTION("stale snapshot") {
        fleet.state.last_applied = SnapshotId{fleet.environment.id, 73};
        CHECK(fleet.estimate() == std::unexpected(PlanningError::StaleSnapshot));
    }
    SECTION("new environment revision") {
        ++fleet.snapshot.id.environment.revision;
        CHECK(fleet.estimate() == std::unexpected(PlanningError::EnvironmentMismatch));
    }
}

TEST_CASE("An unknown robot and duplicate robot observations are distinct errors", "[routing][input]") {
    RouteFixture fleet;
    CHECK(fleet.estimate("B", "absent") == std::unexpected(PlanningError::UnknownRobot));
    fleet.snapshot.robots.push_back({"R1", "B", 2});
    CHECK(fleet.estimate() == std::unexpected(PlanningError::DuplicateRobot));
}

TEST_CASE("Missing endpoints differ from a forbidden destination", "[routing][input]") {
    RouteFixture fleet;
    CHECK(fleet.estimate("unknown") == std::unexpected(PlanningError::UnknownGoal));
    CHECK(fleet.estimate("M") == std::unexpected(PlanningError::DestinationForbidden));
    fleet.robot().node_id = "unknown";
    CHECK(fleet.estimate() == std::unexpected(PlanningError::UnknownStart));
}

TEST_CASE("A zero negative or nonfinite speed never becomes an implicit default", "[routing][input]") {
    RouteFixture fleet;
    for (double value : {0., -1., std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        fleet.robot().max_speed_mps = value;
        CHECK(fleet.estimate() == std::unexpected(PlanningError::InvalidSpeedLimit));
        fleet.robot().max_speed_mps = 1;
        fleet.robot().load_speed_limit_mps = value;
        CHECK(fleet.estimate() == std::unexpected(PlanningError::InvalidSpeedLimit));
        fleet.robot().load_speed_limit_mps.reset();
    }
}

TEST_CASE("An unrepresentable duration fails before conversion to milliseconds", "[routing][input]") {
    RouteFixture fleet;
    fleet.robot().max_speed_mps = 1e-25;
    CHECK(fleet.estimate() == std::unexpected(PlanningError::RouteOutOfRange));
}

TEST_CASE("An exhausted search does not assert that a goal is unreachable", "[routing][budget]") {
    RouteFixture fleet;
    fleet.limit = 0;
    CHECK(fleet.estimate() == std::unexpected(PlanningError::SearchLimitReached));
    const auto here = fleet.estimate("A").value();
    CHECK(here.nodes == std::vector<std::string>{"A"});
    CHECK(here.edges.empty());
    CHECK(here.cost_seconds == 0);
    CHECK(here.travel_time == 0ms);
    fleet.limit = 2; // Два узла обратной волны, для прямого поиска лимит уже исчерпан.
    CHECK(fleet.estimate() == std::unexpected(PlanningError::SearchLimitReached));
    fleet.limit = 3;
    CHECK(fleet.estimate().has_value());
}

TEST_CASE("An interrupted transit chain resumes after the observed incoming edge", "[routing][transit]") {
    RouteFixture fleet;
    fleet.robot().node_id = "M";
    CHECK(fleet.estimate() == std::unexpected(PlanningError::InvalidArrival));
    fleet.robot().incoming_edge_id = "mb";
    CHECK(fleet.estimate() == std::unexpected(PlanningError::InvalidArrival));
    fleet.robot().incoming_edge_id = "am";
    const auto forward = fleet.estimate().value();
    CHECK(forward.edges == std::vector<std::string>{"mb"});
    CHECK(forward.nodes == std::vector<std::string>{"M", "B"});
    CHECK(forward.travel_time == 2000ms);
    CHECK(fleet.estimate("A").value().edges == std::vector<std::string>{"mb", "bm", "ma"});
    fleet.robot().incoming_edge_id = "bm";
    CHECK(fleet.estimate("A").value().edges == std::vector<std::string>{"ma"});
}

TEST_CASE("A forced exit cannot bypass a prohibition of through traffic", "[routing][transit]") {
    auto input = two_way_road();
    input.nodes.back().rules.through = false;
    RouteFixture fleet(std::move(input));
    fleet.robot().node_id = "M";
    fleet.robot().incoming_edge_id = "am";
    CHECK(fleet.estimate().has_value());
    CHECK(fleet.estimate("A") == std::unexpected(PlanningError::NoRoute));
}

TEST_CASE("Different limits in the same snapshot do not share route weights", "[routing][cost]") {
    auto input = two_way_road();
    input.edges[0].max_speed = 0.5;
    input.edges[2].max_speed = 3;
    input.edges[0].cost = 4;
    input.edges[2].cost = 0.25;
    RouteFixture fleet(std::move(input));
    fleet.snapshot.robots.push_back({"R2", "A", 2, 0.25});
    const auto first = fleet.estimate().value();
    CHECK(first.travel_time == 4000ms);
    CHECK(first.penalty_seconds == 4.25);
    CHECK(first.cost_seconds == 8.25);
    const auto second = fleet.estimate("B", "R2").value();
    CHECK(second.travel_time == 12000ms);
    CHECK(second.cost_seconds == 16.25);
    CHECK(fleet.estimate().value() == first);
}

} // namespace
} // namespace traffic_planning_core::test
