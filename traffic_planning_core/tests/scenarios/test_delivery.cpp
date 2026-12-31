#include "../support/CycleFixture.hpp"
#include "../support/FlowFixture.hpp"
#include "../support/PriorityFixture.hpp"
#include "../support/DeadlockFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using enum CommandOutcome;
using namespace std::chrono_literals;

FlowFixture moving_convoy() {
    FlowFixture fleet;
    fleet.chain(5);
    for (int i = 0; i < 5; ++i) fleet.moving(i, 25. - 6 * i, 0.6);
    return fleet;
}

TEST_CASE("Each of the 32 delivered subsets of a convoy retains the original occupancy", "[cycle][delivery]") {
    auto fleet = moving_convoy();
    const auto result = select_base(fleet);
    REQUIRE(result.plans.size() == 5);
    for (unsigned mask = 0; mask < 32; ++mask) {
        CAPTURE(mask);
        auto feedback = responses(result);
        REQUIRE(feedback.commands->size() == 5);
        for (std::size_t i = 0; i < result.plans.size(); ++i) {
            if (!(mask & (1u << i))) feedback.commands->at(result.plans[i].robot_id) = {};
        }
        const auto next = apply_to(fleet, result, feedback);
        REQUIRE(next);
        for (std::size_t i = 0; i < result.plans.size(); ++i) {
            const auto& plan = result.plans[i];
            const auto& before = result.reservations.robots.at(plan.robot_id);
            const auto& actual = next->reservations.robots.at(plan.robot_id);
            const bool delivered = mask & (1u << i);
            CHECK(actual.route->base_end == (delivered ? plan.base_end : plan.previous_end));
            CHECK(actual.occupancy == before.occupancy);
            CHECK(actual.committed.size() == before.committed.size() + (delivered ? plan.required.size() : 0));
            for (const auto& claim : actual.committed) {
                CHECK_FALSE(next->reservations.blocker(plan.robot_id, claim.space));
            }
        }
        CHECK(fleet.planner.apply_feedback(*next, result, feedback) == *next);
    }
    CHECK(fleet.state == PlanningState{});
}

TEST_CASE("One batch can contain all five command outcomes", "[cycle][delivery]") {
    auto fleet = moving_convoy();
    const auto result = select_base(fleet);
    auto feedback = responses(result);
    auto& batch = *feedback.commands;
    batch.at("R2").outcome = Unknown;
    batch.at("R3").outcome = Installed;
    batch.at("R4").outcome = Rejected;
    batch.at("R5") = {};
    complete(fleet, result, feedback);
    const auto& robots = fleet.state.reservations.robots;
    CHECK(robots.at("R1").route->base_end == result.plans[0].base_end);
    CHECK(robots.at("R2").route->pending == PendingExtension{"cmd", result.plans[1].base_end});
    CHECK(robots.at("R3").route->pending == PendingExtension{"cmd", result.plans[2].base_end});
    CHECK(robots.at("R4").committed == result.reservations.robots.at("R4").committed);
    CHECK(robots.at("R5") == result.reservations.robots.at("R5"));
    for (auto& execution : fleet.snapshot.executions) execution.base_end = robots.at(execution.id.robot_id).route->base_end;
    fleet.tick(4100ms);
    const auto updated = select_base(fleet);
    CHECK(updated.plans.at(1).required.empty());
    CHECK(updated.plans.at(2).required.empty());
}

TEST_CASE("A broken final receipt leaves earlier group members untouched", "[cycle][delivery]") {
    auto fleet = moving_convoy();
    const auto result = select_base(fleet);
    auto feedback = responses(result);
    feedback.commands->at("R5").command_id.clear();
    CHECK(apply_to(fleet, result, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
    CHECK(fleet.state == PlanningState{});
}

TEST_CASE("A waiting robot never inherits the crossing grant of another member", "[cycle][delivery]") {
    auto fleet = contest();
    const auto result = select_base(fleet);
    auto feedback = responses(result);
    REQUIRE(feedback.commands->contains("R2"));
    CHECK_FALSE(feedback.commands->contains("R1"));
    feedback.commands->emplace("R1", CommandReceipt{});
    CHECK(apply_to(fleet, result, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
}

TEST_CASE("Admission to the queue must be covered by the actual command", "[cycle][delivery]") {
    auto fleet = contest();
    const auto result = select_base(fleet);
    auto feedback = responses(result, Unknown);
    feedback.passages.push_back({south(), "cmd", PassageOutcome::Admitted});
    auto& receipt = feedback.commands->at("R2");
    SECTION("wrong command") { receipt.command_id = "another"; }
    SECTION("rejected") { receipt.outcome = Rejected; }
    SECTION("not issued") { receipt = {}; }
    SECTION("another visit") { ++feedback.passages.front().passage.passage.visit; }
    SECTION("another request") { feedback.passages.front().passage.request_id = "other"; }
    SECTION("matching command") {
        complete(fleet, result, feedback);
        const auto& waiting = fleet.state.queue.at(west());
        CHECK(waiting.admitted.at(south()) == "cmd");
        CHECK(waiting.passed.empty());
        CHECK(fleet.state.reservations.robots.at("R2").route->pending);
        CHECK(apply_to(fleet, result, feedback) == fleet.state);
        return;
    }
    CHECK(apply_to(fleet, result, feedback) == std::unexpected(PlanningError::FeedbackMismatch));
}

TEST_CASE("Settling a crossing command never counts as physical passage", "[cycle][delivery]") {
    auto fleet = contest();
    const auto result = select_base(fleet);
    auto batch = responses(result, Installed);
    batch.passages.push_back({south(), "cmd", PassageOutcome::Admitted});
    complete(fleet, result, batch);
    CommandFeedback reply{result.source, batch.commands->at("R2")};
    SECTION("unknown") { reply.receipt.outcome = Unknown; }
    SECTION("accepted") { reply.receipt.outcome = Accepted; }
    SECTION("rejected") { reply.receipt.outcome = Rejected; }
    SECTION("not handed off") { reply.receipt.outcome = CancelledBeforeSend; }
    const auto next = fleet.planner.apply_feedback(fleet.state, reply).value();
    const auto& waiting = next.queue.at(west());
    const bool retained = reply.receipt.outcome == Accepted || reply.receipt.outcome == Unknown;
    CHECK(waiting.admitted.contains(south()) == retained);
    CHECK(waiting.passed.empty());
    CHECK(fleet.planner.apply_feedback(next, reply) == next);
}

TEST_CASE("Keeping a complete route needs no fabricated command receipt", "[cycle][delivery]") {
    MotionFixture fleet(timed_path(), 3);
    const auto result = select_base(fleet);
    REQUIRE(result.plans.front().decision == Decision::Keep);
    const auto feedback = responses(result);
    CHECK(feedback.commands->empty());
    complete(fleet, result, feedback);
    CHECK(fleet.state.reservations == result.reservations);
    CHECK(fleet.state.commands.empty());
}

TEST_CASE("A station obligation survives an unknown delivery", "[cycle][delivery]") {
    auto map = timed_path();
    map.stations.push_back({"load", StationKind::Loading, {8, 2}, {"C"}});
    ReservationFixture fleet(map);
    fleet.execution().station_visits.emplace(2, "load");
    const auto result = select_base(fleet);
    complete(fleet, result, Unknown);
    CHECK(fleet.state.reservations.robots.at("R1").route->stations.at(2) == "load");
    fleet.execution().station_visits.clear();
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
}

TEST_CASE("The escape is not counted as clearance until a physical observation", "[cycle][delivery]") {
    auto fleet = exchange(with_pocket());
    const auto result = select_base(fleet);
    REQUIRE(result.plans.front().cycle == CycleAction::Yield);
    complete(fleet, result, Unknown);
    const auto& table = fleet.state.reservations;
    CHECK(table.robots.at("R1").route->edges == std::vector<std::string>{"ap"});
    CHECK(table.robots.at("R1").route->pending);
    CHECK(table.robots.at("R2").route->base_end == 0);
    CHECK(table.robots.at("R1").occupancy == result.reservations.robots.at("R1").occupancy);
}

TEST_CASE("Only a potentially issued entry needs the additional protected return", "[cycle][delivery]") {
    SippFixture fleet({.nodes = {{"J", {0, 0}}, {"T", {0, 5}}},
                       .edges = {{"jt", "J", "T"}, {"tj", "T", "J"}}});
    fleet.set_path("R1", "J", {"jt", "tj"}, 0);
    request_move(fleet, "R1", "T");
    const auto result = select_base(fleet);
    REQUIRE(result.plans.front().return_exit);
    SECTION("rejected") {
        complete(fleet, result, Rejected);
        CHECK(fleet.state.returns.empty());
    }
    SECTION("unknown then rejected while offline") {
        complete(fleet, result, Unknown);
        REQUIRE(fleet.state.returns.size() == 1);
        fleet.snapshot.movements.clear();
        fleet.sample().connected = false;
        fleet.accept();
        CHECK(fleet.state.returns.size() == 1);
        fleet.execution().rejected_extension_id = "cmd";
        fleet.accept();
        CHECK(fleet.state.returns.empty());
    }
    SECTION("accepted with lost continuation") {
        complete(fleet, result, Accepted);
        fleet.snapshot.movements.clear();
        fleet.execution().base_end = 1;
        fleet.execution().edges.resize(1);
        fleet.accept();
        CHECK(fleet.state.returns.size() == 1);
    }
}

} // namespace
} // namespace traffic_planning_core::test
