#include "../support/PriorityFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A mission defaults to NORMAL and preserves the four Control levels", "[priority]") {
    CHECK(MovementRequest{}.priority == MissionPriority::Normal);
    CHECK(static_cast<int>(MissionPriority::Low) == 0);
    CHECK(static_cast<int>(MissionPriority::Normal) == 1);
    CHECK(static_cast<int>(MissionPriority::High) == 2);
    CHECK(static_cast<int>(MissionPriority::Critical) == 3);
    CHECK_FALSE(GroupSearchOptions{}.max_passes);
}

TEST_CASE("The more urgent mission wins every unequal pair before group loss", "[priority]") {
    for (int a = 0; a < 4; ++a) {
        for (int b = 0; b < 4; ++b) {
            CAPTURE(a, b);
            auto fleet = pbs_crossing();
            fleet.snapshot.movements[0].priority = static_cast<MissionPriority>(a);
            fleet.snapshot.movements[1].priority = static_cast<MissionPriority>(b);
            fleet.snapshot.robots[1].max_speed_mps = 0.5;
            const auto group = crossing_order(fleet);
            REQUIRE_FALSE(group.failure);
            REQUIRE(group.queue.size() == 1);
            const auto& choice = group.queue.front();
            CHECK(choice.first == (b > a ? south() : west()));
            CHECK(choice.waiting == (b > a ? west() : south()));
            CHECK(choice.reason == (a == b ? QueueReason::GroupCost : QueueReason::Mission));
            CHECK(choice.ready);
            CHECK(choice.countable);
            CHECK(group.cost.total_loss == (b > a ? 12s : 6s));
            CHECK(disjoint(group));
        }
    }
}

TEST_CASE("PBS prefers a continuation to a new start without bypassing a protected turn", "[priority]") {
    auto fleet = pbs_crossing();
    fleet.snapshot.executions.pop_back();
    fleet.snapshot.robots.back().stationary = StationaryObservation{10, fleet.snapshot.now, 1s, {0, -3}};
    auto& start = fleet.snapshot.movements.back();
    start.timing->idle_surroundings.emplace();
    SECTION("both orders are possible") {
        const auto group = crossing_order(fleet);
        REQUIRE_FALSE(group.failure);
        CHECK(group.queue.at(0).first == west());
        CHECK(group.queue.at(0).reason == QueueReason::Extension);
        CHECK(disjoint(group));
    }
    SECTION("an urgent start retains mission priority") {
        start.priority = MissionPriority::Critical;
        const auto group = crossing_order(fleet);
        REQUIRE_FALSE(group.failure);
        CHECK(group.queue.at(0).first == south());
        CHECK(group.queue.at(0).reason == QueueReason::Mission);
    }
    SECTION("longer waiting time still decides a tie in mission priority") {
        fleet.snapshot.now += 100ms;
        fleet.state.queue[south()].since = 0ms;
        const auto group = crossing_order(fleet);
        REQUIRE_FALSE(group.failure);
        CHECK(group.queue.at(0).first == south());
        CHECK(group.queue.at(0).reason == QueueReason::WaitingTime);
    }
    SECTION("the waiting start has earned a protected turn") {
        fleet.state.queue[south()].passed = {west()};
        const auto group = crossing_order(fleet, 1);
        REQUIRE_FALSE(group.failure);
        CHECK(group.queue.at(0).first == south());
        CHECK(group.queue.at(0).reason == QueueReason::Protected);
        CHECK(disjoint(group));
    }
    SECTION("only the opposite order fits the arrival window") {
        start.timing->latest_arrival = 6s;
        const auto group = crossing_order(fleet);
        REQUIRE_FALSE(group.failure);
        CHECK(group.queue.at(0).first == south());
        CHECK(group.queue.at(0).reason == QueueReason::FeasibleOrder);
        CHECK(disjoint(group));
    }
}

TEST_CASE("PBS explores the preferred order first even when only one child fits", "[priority]") {
    const auto group = crossing_order(contest(), 2, 2);
    REQUIRE_FALSE(group.failure);
    CHECK(group.limited);
    CHECK(group.queue.at(0).first == south());
    CHECK_FALSE(group.queue.at(0).countable);
}

TEST_CASE("A gap before a HIGH mission does not delay a NORMAL mission", "[priority]") {
    auto fleet = contest();
    fleet.snapshot.executions.back().operations.push_back({"load", 0, 6s});
    const auto result = compare_queue(fleet).value();
    std::size_t paths{};
    for (const auto& group : result.proposals) {
        REQUIRE_FALSE(group.failure);
        CHECK(group.cost.total_loss == 0ms);
        CHECK(group.queue.empty());
        paths += group.routes.size();
    }
    CHECK(paths == 2);
}

TEST_CASE("A deadline that leaves only one feasible order excludes a fictional pass", "[priority]") {
    auto fleet = contest();
    fleet.snapshot.movements.front().timing->latest_arrival = 6s;
    const auto group = crossing_order(fleet);
    REQUIRE_FALSE(group.failure);
    const auto& choice = group.queue.at(0);
    CHECK(choice.first == west());
    CHECK(choice.reason == QueueReason::FeasibleOrder);
    CHECK_FALSE(choice.countable);
    CHECK(disjoint(group));
}

TEST_CASE("Even CRITICAL cannot revoke an issued right", "[priority]") {
    auto fleet = contest();
    fleet.snapshot.movements.back().priority = MissionPriority::Critical;
    fleet.execution().base_end = 1;
    const auto group = crossing_order(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.queue.empty());
    CHECK(group.routes.at("R2").loss == 6s);
    CHECK(group.routes.at("R2").route.schedule->dependencies.front().owner == "R1");
    apply_cycle(fleet);
    CHECK(fleet.state.queue.empty());
}

TEST_CASE("A protected request does not override an existing grant to another robot", "[priority]") {
    auto fleet = contest();
    fleet.state.queue[west()].passed = {south()};
    fleet.snapshot.executions.back().base_end = 1;
    const auto group = crossing_order(fleet, 1);
    REQUIRE_FALSE(group.failure);
    CHECK(group.routes.at("R1").loss == 6s);
    CHECK(group.queue.empty());
}

TEST_CASE("A pending command remains protected across a priority change", "[priority]") {
    auto fleet = contest();
    fleet.execution().pending_extension = PendingExtension{"sent", 1};
    const auto result = compare_queue(fleet).value();
    const auto& group = result.proposals.at(0);
    CHECK(group.failure);
    CHECK(group.queue.empty());
    CHECK(group.routes.empty());
    CHECK(result.reservations.robots.at("R1").route->pending->command_id == "sent");
}

TEST_CASE("Ready time breaks a tie only at the same passage and for the same request", "[priority]") {
    auto fleet = pbs_crossing();
    next_cycle(fleet, 2s);
    auto key = south();
    bool same = false;
    SECTION("same turn") { same = true; }
    SECTION("later pass over the same lane") { ++key.passage.visit; }
    SECTION("a new request") { key.request_id = "old"; }
    SECTION("another edge at the same index") { key.passage.element_id = "other"; }
    SECTION("the node is distinct from its incoming edge") { key.passage.on_lane = false; }
    fleet.state.queue[key].since = 1s;
    const auto group = crossing_order(fleet);
    CHECK(group.queue.at(0).first == (same ? south() : west()));
    CHECK(group.queue.at(0).reason == (same ? QueueReason::WaitingTime : QueueReason::GroupCost));
}

TEST_CASE("Earned protection is inactive during an unfinished operation", "[priority]") {
    auto fleet = contest();
    fleet.state.queue[west()].passed = {south()};
    fleet.execution().operations.push_back({"load", 0, 2s});
    const auto group = crossing_order(fleet, 1);
    REQUIRE_FALSE(group.failure);
    const auto& decision = group.queue.at(0);
    CHECK(decision.first == south());
    CHECK_FALSE(decision.ready);
    CHECK_FALSE(decision.countable);
    CHECK(group.routes.at("R1").loss == 4s);
}

TEST_CASE("An unconfigured limit does not silently use two as a production value", "[priority]") {
    auto fleet = contest();
    fleet.state.queue[west()].passed = {south()};
    CHECK(crossing_order(fleet, 1).queue.at(0).first == west());
    CHECK(crossing_order(fleet, {}).queue.at(0).first == south());
}

TEST_CASE("A protected request still needs a feasible forward order", "[priority]") {
    auto fleet = contest();
    fleet.state.queue[west()].passed = {south()};
    fleet.snapshot.movements[1].timing->latest_arrival = 6s;
    const auto group = crossing_order(fleet, 1);
    REQUIRE_FALSE(group.failure);
    CHECK(group.queue.at(0).first == south());
    CHECK(group.queue.at(0).reason == QueueReason::FeasibleOrder);
    CHECK_FALSE(group.queue.at(0).countable);
    CHECK(disjoint(group));
}

TEST_CASE("When both turns are protected the older wait cannot be overtaken by a newer CRITICAL", "[priority]") {
    auto fleet = contest();
    next_cycle(fleet, 5s);
    fleet.snapshot.movements[1].priority = MissionPriority::Critical;
    fleet.state.queue[west()] = QueueEntry{0ms, {}, {south()}};
    fleet.state.queue[south()] = QueueEntry{4s, {}, {west()}};
    const auto group = crossing_order(fleet, 1);
    REQUIRE_FALSE(group.failure);
    CHECK(group.queue.at(0).first == west());
    CHECK(group.queue.at(0).reason == QueueReason::WaitingTime);
}

TEST_CASE("PBS examines the protected turn first even under a small budget", "[priority]") {
    auto fleet = contest();
    fleet.snapshot.movements[1].priority = MissionPriority::Critical;
    fleet.state.queue[west()] = QueueEntry{0ms, {}, {south()}};
    const auto group = crossing_order(fleet, 1, 2);
    CHECK(group.limited);
    CHECK(group.queue.at(0).first == west());
    CHECK(group.queue.at(0).reason == QueueReason::Protected);
    CHECK_FALSE(group.queue.at(0).countable);
}

TEST_CASE("An unfinished operation with a zero estimate is not confirmed readiness", "[priority]") {
    auto fleet = contest();
    fleet.execution().operations.push_back({"load", 0, 0ms});
    const auto group = crossing_order(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK_FALSE(group.queue.at(0).ready);
    CHECK_FALSE(group.queue.at(0).countable);
    apply_cycle(fleet);
    CHECK(fleet.state.queue.empty());
}

TEST_CASE("An invalid priority, zero limit and inconsistent queue time are rejected", "[priority]") {
    auto fleet = contest();
    const auto invalid = std::unexpected(PlanningError::InvalidGroupRequest);
    CHECK(compare_queue(fleet, 0) == invalid);
    SECTION("priority") { fleet.snapshot.movements[0].priority = static_cast<MissionPriority>(4); }
    SECTION("negative time") { fleet.state.queue[west()].since = -1ms; }
    SECTION("later than the snapshot") { fleet.state.queue[west()].since = 1ms; }
    CHECK(compare_queue(fleet) == invalid);
}

TEST_CASE("Reordering the inputs cannot change priority decisions", "[priority]") {
    auto fleet = contest();
    const auto expected = compare_queue(fleet)->proposals;
    std::ranges::reverse(fleet.snapshot.movements);
    std::ranges::reverse(fleet.snapshot.executions);
    std::ranges::reverse(fleet.snapshot.robots);
    CHECK(compare_queue(fleet)->proposals == expected);
}

} // namespace
} // namespace traffic_planning_core::test
