#include "../support/PriorityFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

PassageReceipt receipt(PassageOutcome outcome, std::string command = "cmd") {
    return {south(), std::move(command), outcome};
}

TEST_CASE("A probe and a discarded result cannot age or advance the queue", "[queue]") {
    auto fleet = contest();
    const auto before = fleet.state;
    const auto result = compare_queue(fleet).value();
    CHECK(compare_queue(fleet)->proposals == result.proposals);
    CHECK(fleet.state == before);
    const ExecutionFeedback discarded{result.source, ApplicationStatus::Discarded, {receipt(PassageOutcome::Admitted)}};
    CHECK(fleet.planner.apply_feedback(fleet.state, result, discarded).value() == before);
}

TEST_CASE("The selected order starts a wait but grants neither a passage nor a credit", "[queue]") {
    auto fleet = contest();
    apply_cycle(fleet);
    REQUIRE(fleet.state.queue.size() == 1);
    const auto& entry = fleet.state.queue.at(west());
    CHECK(entry.since == 0ms);
    CHECK(entry.ahead == south());
    CHECK(entry.admitted.empty());
    CHECK(entry.passed.empty());
    CHECK(fleet.state.reservations.robots.at("R2").route->base_end == 0);
}

TEST_CASE("Planning again and replaying State do not restart an accepted wait", "[queue]") {
    auto fleet = contest();
    next_cycle(fleet, 500ms);
    apply_cycle(fleet);
    const auto waiting = fleet.state.queue;
    for (int i = 0; i < 5; ++i) {
        apply_cycle(fleet);
        CHECK(fleet.state.queue == waiting);
    }
    CHECK(fleet.state.queue.at(west()).since == 500ms);
}

TEST_CASE("Only a matching physical use after admission counts once across snapshots", "[queue]") {
    auto fleet = contest();
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    CHECK(fleet.state.queue.at(west()).admitted.at(south()) == "cmd");
    CHECK(fleet.state.queue.at(west()).passed.empty());
    apply_cycle(fleet, {receipt(PassageOutcome::Used, "older")});
    CHECK(fleet.state.queue.at(west()).passed.empty());
    apply_cycle(fleet, {receipt(PassageOutcome::Used)});
    CHECK(fleet.state.queue.at(west()).admitted.empty());
    CHECK(fleet.state.queue.at(west()).passed == std::set<PassageKey>{south()});
    apply_cycle(fleet, {receipt(PassageOutcome::Used)});
    CHECK(fleet.state.queue.at(west()).passed.size() == 1);
}

TEST_CASE("Rejected, unknown and unrelated commands add no credit", "[queue]") {
    auto fleet = contest();
    SECTION("no grant") { apply_cycle(fleet, {receipt(PassageOutcome::Used)}); }
    SECTION("rejection") {
        apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
        apply_cycle(fleet, {receipt(PassageOutcome::Rejected)});
        CHECK(fleet.state.queue.at(west()).admitted.empty());
        apply_cycle(fleet, {receipt(PassageOutcome::Used)});
    }
    SECTION("another visit") {
        apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
        auto other = receipt(PassageOutcome::Used);
        ++other.passage.passage.visit;
        apply_cycle(fleet, {other});
    }
    SECTION("different request") {
        apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
        auto other = receipt(PassageOutcome::Used);
        other.passage.request_id = "another";
        apply_cycle(fleet, {other});
    }
    CHECK(fleet.state.queue.at(west()).passed.empty());
}

TEST_CASE("A command retry has its own identity without creating another pass", "[queue]") {
    auto fleet = contest();
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    apply_cycle(fleet, {receipt(PassageOutcome::Rejected)});
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted, "retry")});
    apply_cycle(fleet, {receipt(PassageOutcome::Used)});
    CHECK(fleet.state.queue.at(west()).passed.empty());
    apply_cycle(fleet, {receipt(PassageOutcome::Used, "retry")});
    CHECK(fleet.state.queue.at(west()).passed.size() == 1);
}

TEST_CASE("Admission cannot be inferred when the opposite ordering was never feasible", "[queue]") {
    auto fleet = contest();
    fleet.snapshot.movements[1].timing->latest_arrival = 6s;
    const auto result = compare_queue(fleet).value();
    REQUIRE_FALSE(result.proposals.at(0).queue.at(0).countable);
    const ExecutionFeedback grant{result.source, ApplicationStatus::Applied, {receipt(PassageOutcome::Admitted)}};
    CHECK(fleet.planner.apply_feedback(fleet.state, result, grant) == std::unexpected(PlanningError::FeedbackMismatch));
    CHECK(fleet.state.queue.empty());
}

TEST_CASE("A repeated feedback receipt for the same snapshot changes nothing", "[queue]") {
    const auto fleet = contest();
    const auto result = compare_queue(fleet).value();
    const ExecutionFeedback grant{result.source, ApplicationStatus::Applied, {receipt(PassageOutcome::Admitted)}};
    const auto accepted = fleet.planner.apply_feedback(fleet.state, result, grant).value();
    CHECK(fleet.planner.apply_feedback(accepted, result, grant).value() == accepted);
}

TEST_CASE("A repeated grant remains idempotent when the next cycle has no route requests", "[queue]") {
    auto fleet = contest();
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    const auto pending = fleet.state.queue;
    fleet.snapshot.movements.clear();
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    CHECK(fleet.state.queue == pending);
    apply_cycle(fleet, {receipt(PassageOutcome::Used)});
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    CHECK(fleet.state.queue.at(west()).admitted.empty());
    CHECK(fleet.state.queue.at(west()).passed.size() == 1);
}

TEST_CASE("Retiring a competing request cancels its pending credit but preserves the wait", "[queue]") {
    auto fleet = contest();
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    fleet.snapshot.movements.clear();
    apply_cycle(fleet, {}, {south()});
    apply_cycle(fleet, {receipt(PassageOutcome::Used)});
    const auto& active = fleet.state.queue.at(west());
    CHECK(active.since == 0ms);
    CHECK_FALSE(active.ahead);
    CHECK(active.admitted.empty());
    CHECK(active.passed.empty());
}

TEST_CASE("A stale command or invalid event batch cannot partly update the queue", "[queue]") {
    auto fleet = contest();
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    const auto before = fleet.state;
    const auto result = compare_queue(fleet).value();
    ExecutionFeedback update{result.source, ApplicationStatus::Applied};
    SECTION("overwriting an outstanding command") { update.passages = {receipt(PassageOutcome::Admitted, "other")}; }
    SECTION("contradictory outcomes") {
        update.passages = {receipt(PassageOutcome::Used), receipt(PassageOutcome::Rejected)};
    }
    SECTION("missing command ID") { update.passages = {receipt(PassageOutcome::Used, "")}; }
    SECTION("invalid completion after a valid event") {
        update.passages = {receipt(PassageOutcome::Used)};
        update.finished.emplace_back();
    }
    SECTION("wrong source") { ++update.source.sequence; }
    CHECK(fleet.planner.apply_feedback(fleet.state, result, update) == std::unexpected(PlanningError::FeedbackMismatch));
    CHECK(fleet.state == before);
}

TEST_CASE("History survives a split and only confirmed progress retires the corresponding visit", "[queue]") {
    auto fleet = contest();
    apply_cycle(fleet, {receipt(PassageOutcome::Admitted)});
    fleet.snapshot.movements.clear();
    apply_cycle(fleet, {receipt(PassageOutcome::Used)});
    const auto history = fleet.state.queue.at(west());
    CHECK(history.passed.size() == 1);
    auto later = west();
    later.passage.visit += 2;
    apply_cycle(fleet, {}, {later});
    CHECK(fleet.state.queue.at(west()) == history);
    apply_cycle(fleet, {}, {west()});
    CHECK(fleet.state.queue.empty());
}

TEST_CASE("Two distinct real passages protect NORMAL against a new CRITICAL arrival", "[priority][queue]") {
    SippFixture fleet({.nodes = {{"W", {-6, 0}}, {"E", {6, 0}}, {"S2", {-3, -4}}, {"N2", {-3, 4}},
                                 {"S3", {0, -4}}, {"N3", {0, 4}}, {"S4", {3, -4}}, {"N4", {3, 4}}},
                       .edges = {{"we", "W", "E"}, {"v2", "S2", "N2"}, {"v3", "S3", "N3"}, {"v4", "S4", "N4"}}});
    fleet.set_path("R1", "W", {"we"}, 0);
    request_move(fleet, "R1", "E");
    for (int i = 2; i <= 4; ++i) {
        const auto n = std::to_string(i);
        const auto x = (i - 3) * 3.;
        fleet.add_idle("R" + n, "S" + n, {x, -4});
        auto& current = fleet.snapshot.robots.back();
        current.geometry->heading_rad = quarter_turn_rad;
        request_move(fleet, current.robot_id, "N" + n);
        fleet.snapshot.movements.back().priority = i == 4 ? MissionPriority::Critical : MissionPriority::High;
        const auto group = crossing_order(fleet);
        REQUIRE_FALSE(group.failure);
        const auto& decision = group.queue.at(0);
        if (i == 4) {
            CHECK(decision.first == west());
            CHECK(decision.reason == QueueReason::Protected);
            CHECK(group.routes.at("R1").loss == 0ms);
            CHECK(disjoint(group));
            break;
        }
        REQUIRE(decision.waiting == west());
        REQUIRE(decision.countable);
        apply_cycle(fleet, {{decision.first, "grant-" + n, PassageOutcome::Admitted}});
        fleet.snapshot.movements.pop_back();
        current.node_id = "N" + n;
        current.stationary->position = {x, 4};
        ++current.stationary->sequence;
        current.stationary->observed_at = fleet.snapshot.now;
        apply_cycle(fleet, {{decision.first, "grant-" + n, PassageOutcome::Used}});
        CHECK(fleet.state.queue.at(west()).since == 0ms);
        CHECK(fleet.state.queue.at(west()).passed.size() == static_cast<std::size_t>(i - 1));
    }
}

} // namespace
} // namespace traffic_planning_core::test
