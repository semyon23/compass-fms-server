#include "api/PlanningMetricsJson.hpp"
#include "planning/tests/MapFixture.hpp"

namespace fleet_control::planning::maps_test {
namespace {

metrics::Cycle& record(metrics::Timeline& history, std::uint64_t number) {
    auto state = fixture::reading().stamp;
    state.registration = "reg6";
    state.dispatch_tick_us = 1000;
    history.changed("R6", state);
    const traffic::SnapshotId id{original, number};
    history.begin(id, fixture::arrival, metrics::Trigger::Inputs);
    return *history.finish(id, metrics::Completion::Applied, 500us);
}

metrics::Command sent(const std::string& id) {
    metrics::Command command{id, "order", 2, 1, 3, 5, true};
    command.delivery = metrics::Order{"M", "order", 2, fixture::session, "reg7", fixture::arrival.wall, 16000};
    return command;
}

TEST_CASE("Cycle details distinguish branch exhaustion with a solution from proven scheduling failure") {
    metrics::Timeline history;
    auto& cycle = record(history, 42);
    cycle.groups.push_back({{"R6", "R7"}, 256, true, true, {}, true});
    cycle.groups.push_back({{"R8", "R9"}, 256, true, true, traffic::PlanningError::SearchLimitReached, false});
    cycle.groups.push_back({{"R4", "R5"}, 3, false, false, traffic::PlanningError::NoCompatibleSchedule, false});
    const auto result = api::planning_metrics(history, original, {}, fixture::arrival.wall + 1s);
    const auto& groups = result.at("cycle").at("groups");
    REQUIRE(groups.size() == 3);
    CHECK(groups.at(0).at("solutionFound") == true);
    CHECK(groups.at(0).at("branchLimitReached") == true);
    CHECK(groups.at(0).at("failure").is_null());
    CHECK(groups.at(1).at("solutionFound") == false);
    CHECK(groups.at(1).at("failure") == "SEARCH_LIMIT_REACHED");
    CHECK(groups.at(2).at("failure") == "NO_COMPATIBLE_SCHEDULE");
    CHECK(result.at("planMs").at("mean") == 0.5);
    CHECK(result.at("stateToOrderMs").at("count") == 0);
    CHECK(result.at("stateToOrderMs").at("mean").is_null());
}

TEST_CASE("State from one robot can trigger another order without converting missing replies to zero") {
    metrics::Timeline history;
    auto& cycle = record(history, 1);
    auto& waiting = cycle.robots["R6"];
    waiting.checked = true;
    waiting.decision = traffic::Decision::Wait;
    waiting.remaining_m = 0.;
    auto& following = cycle.robots["R7"];
    following.command = sent("c7");
    following.command->delivery->ack_at = fixture::arrival.wall + 24ms;
    following.command->delivery->ack_us = 40000;
    cycle.robots["R8"].command = sent("c8");
    auto& rejected = cycle.robots["R9"].command;
    rejected = sent("c9");
    rejected->outcome = dispatch::Handling::Rejected;
    const auto result = api::planning_metrics(history, original, {}, fixture::arrival.wall + 1s);
    CHECK(result.at("cycle").at("triggerRobotId") == "R6");
    CHECK(result.at("cycle").at("robots").at(0).at("beforeM") == 0.);
    CHECK(result.at("cycle").at("robots").at(0).at("stateToOrderMs").is_null());
    CHECK(result.at("outcomes").at("NO_COMMAND") == 1);
    CHECK(result.at("outcomes").at("REJECTED") == 1);
    CHECK(result.at("ordersAwaitingAck") == 1);
    CHECK(result.at("stateToOrderMs").at("count") == 3);
    CHECK(result.at("stateToOrderMs").at("mean") == 15.);
    CHECK(result.at("orderToAckMs").at("count") == 1);
    CHECK(result.at("orderToAckMs").at("p95") == 24.);
}

TEST_CASE("Only monotonic ticks from the same Dispatch instance form a State to Order pair") {
    metrics::Timeline history;
    auto& cycle = record(history, 1);
    auto& robot = cycle.robots["R6"];
    robot.command = sent("c6");
    SECTION("Dispatch restarted") { cycle.changes.at("R6").session.dispatch_instance = "old"; }
    SECTION("No triggering State") { cycle.trigger = metrics::Trigger::Deadline; }
    SECTION("Earlier order") { robot.command->delivery->queued_us = 999; }
    SECTION("Legacy stamp") { cycle.changes.at("R6").dispatch_tick_us.reset(); }
    const auto result = api::planning_metrics(history, original, {}, fixture::arrival.wall);
    CHECK(result.at("stateToOrderMs").at("count") == 0);
    CHECK(result.at("stateToOrderMs").at("p95").is_null());
    CHECK(result.at("orderToAckMs").at("max").is_null());
}

TEST_CASE("Metrics reads filter by cycle start, isolate maps and do not consume history") {
    metrics::Timeline history;
    record(history, 1);
    const traffic::SnapshotId id{original, 2};
    auto next = fixture::arrival;
    next.wall += 1s;
    history.begin(id, next, metrics::Trigger::Validation);
    history.finish(id, metrics::Completion::Applied, 1ms);
    const auto query = api::metrics_query("1970-01-01T00:00:21Z", "1970-01-01T00:00:22Z", "p1");
    REQUIRE(query);
    const auto result = api::planning_metrics(history, original, *query, next.wall);
    CHECK(result.at("cycle").at("cycleId") == "p1");
    CHECK(result.at("validationMs").at("count") == 0);
    CHECK(api::planning_metrics(history, updated, {}, next.wall).at("cycle").is_null());
    CHECK(api::planning_metrics(history, original, {}, next.wall).at("validationMs").at("count") == 1);
    CHECK(history.cycles().size() == 2);
    CHECK_FALSE(api::metrics_query("bad", {}, {}));
    CHECK_FALSE(api::metrics_query("1970-01-01T00:00:22Z", "1970-01-01T00:00:22Z", {}));
    CHECK_FALSE(api::metrics_query({}, {}, "p42x"));
    CHECK_FALSE(api::metrics_query({}, {}, "p0"));
}

} // namespace
} // namespace fleet_control::planning::maps_test
