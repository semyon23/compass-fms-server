#include "traffic_planning_core/TrafficPlanner.hpp"

#include <catch2/catch_test_macros.hpp>

namespace {

using namespace traffic_planning_core;
using namespace std::chrono_literals;

struct Fleet {
    TrafficPlanner planner;
    PlanningEnvironment environment = planner.prepare_environment({"warehouse", 10, 1}).value();
    PlanningSnapshot snapshot{{environment.id, 125}, 2500ms, {}};
    PlanningState state;

    PlanningRequest request() const { return {environment, snapshot, state}; }
};

TEST_CASE("Preparing an environment requires a map identifier", "[environment]") {
    const TrafficPlanner planner;
    CHECK(planner.prepare_environment({"", 10, 1}) == std::unexpected(PlanningError::MissingMapId));
}

TEST_CASE("An empty cycle preserves the snapshot identity and has no implicit state", "[planning]") {
    const Fleet fleet;
    const auto first = fleet.planner.plan(fleet.request()).value();
    const auto second = fleet.planner.plan(fleet.request()).value();

    CHECK(first.source == fleet.snapshot.id);
    CHECK(first.plans.empty());
    CHECK(second.source == first.source);
    CHECK(second.plans.empty());
    CHECK_FALSE(fleet.state.last_applied.has_value());
}

TEST_CASE("The snapshot must belong to the prepared environment", "[planning]") {
    Fleet fleet;
    auto& id = fleet.snapshot.id.environment;
    SECTION("different map") { id.map_id = "other"; }
    SECTION("different map version") { ++id.map_version; }
    SECTION("changed profiles or restrictions") { ++id.revision; }

    const auto mismatch = std::unexpected(PlanningError::EnvironmentMismatch);
    CHECK(fleet.planner.plan(fleet.request()) == mismatch);
    CHECK(fleet.planner.evaluate_route(fleet.request(), {"request", "R1", "A"}) == mismatch);
}

TEST_CASE("A previous state cannot migrate silently to a changed environment", "[planning]") {
    Fleet fleet;
    fleet.state.last_applied = fleet.snapshot.id;
    ++fleet.snapshot.id.environment.revision;
    const auto revised = fleet.planner.prepare_environment(fleet.snapshot.id.environment).value();
    CHECK(fleet.planner.plan({revised, fleet.snapshot, fleet.state}) ==
          std::unexpected(PlanningError::EnvironmentMismatch));
}

TEST_CASE("Until routing is available neither evaluation nor planning grants movement", "[planning]") {
    Fleet fleet;
    const MovementRequest move{"request", "R1", "A"};
    const auto unavailable = std::unexpected(PlanningError::RoutingUnavailable);
    CHECK(fleet.planner.evaluate_route(fleet.request(), move) == unavailable);
    CHECK(fleet.planner.plan(fleet.request()).value().plans.empty());

    fleet.snapshot.movements.push_back(move);
    CHECK(fleet.planner.plan(fleet.request()) == unavailable);
    CHECK_FALSE(fleet.state.last_applied.has_value());
}

TEST_CASE("Feedback advances only the returned state and is idempotent", "[feedback]") {
    const Fleet fleet;
    const auto result = fleet.planner.plan(fleet.request()).value();
    const ExecutionFeedback accepted{result.source, ApplicationStatus::Applied};
    const auto next = fleet.planner.apply_feedback(fleet.state, result, accepted).value();

    CHECK(next.last_applied == fleet.snapshot.id);
    CHECK_FALSE(fleet.state.last_applied.has_value());
    CHECK(fleet.planner.apply_feedback(next, result, accepted).value() == next);
}

TEST_CASE("Discarded proposals leave the previous state unchanged", "[feedback]") {
    Fleet fleet;
    fleet.state.last_applied = SnapshotId{fleet.environment.id, 124};
    const auto result = fleet.planner.plan(fleet.request()).value();
    const ExecutionFeedback rejected{result.source, ApplicationStatus::Discarded};
    CHECK(fleet.planner.apply_feedback(fleet.state, result, rejected).value() == fleet.state);
}

TEST_CASE("Feedback is bound to the exact snapshot and environment", "[feedback]") {
    const Fleet fleet;
    const auto result = fleet.planner.plan(fleet.request()).value();
    ExecutionFeedback wrong{result.source, ApplicationStatus::Applied};
    SECTION("another cycle") { ++wrong.source.sequence; }
    SECTION("another environment") { ++wrong.source.environment.revision; }
    CHECK(fleet.planner.apply_feedback(fleet.state, result, wrong) ==
          std::unexpected(PlanningError::FeedbackMismatch));
}

TEST_CASE("A delayed snapshot or receipt cannot roll back progress", "[feedback]") {
    Fleet fleet;
    const auto old = fleet.planner.plan(fleet.request()).value();
    const ExecutionFeedback delayed{old.source, ApplicationStatus::Applied};
    fleet.state.last_applied = SnapshotId{fleet.environment.id, 126};
    const auto stale = std::unexpected(PlanningError::StaleSnapshot);
    CHECK(fleet.planner.plan(fleet.request()) == stale);
    CHECK(fleet.planner.apply_feedback(fleet.state, old, delayed) == stale);
}

TEST_CASE("Feedback cannot introduce a movement decision into an empty cycle", "[feedback]") {
    const Fleet fleet;
    auto result = fleet.planner.plan(fleet.request()).value();
    result.plans.push_back({"request", "R1", Decision::Start});
    const ExecutionFeedback accepted{result.source, ApplicationStatus::Applied};
    CHECK(fleet.planner.apply_feedback(fleet.state, result, accepted) ==
          std::unexpected(PlanningError::RoutingUnavailable));
}

} // namespace
