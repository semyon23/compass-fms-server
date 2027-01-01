#include "../support/CycleFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

constexpr AdmissionOptions periodic{.horizon = BaseHorizon{8., 4., 200ms}};
constexpr AdmissionOptions nodes_only{.horizon = BaseHorizon{8., 4.}};

FlowFixture straight_road(std::size_t end = 4) {
    auto map = corridor();
    for (auto& node : map.nodes) node.position.x *= 2. / 3.;
    FlowFixture fleet(map);
    fleet.route("R1", 0, 10, end);
    return fleet;
}

TEST_CASE("A base of eight metres includes what is left of the current grant", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    const auto held = select_base(fleet, periodic);
    const auto& review = held.motion.front().base_review;
    REQUIRE(review);
    CHECK(review->remaining_m == 6.);
    CHECK_FALSE(review->due());
    CHECK(held.plans.front().reason == FlowReason::BaseSufficient);

    SECTION("exactly four metres") { fleet.at_node(2); }
    SECTION("three metres") { fleet.on_edge(2, {5, 0}); }
    const auto granted = select_base(fleet, periodic);
    const auto& plan = granted.plans.front();
    REQUIRE(plan.decision == Decision::Extend);
    CHECK(granted.motion.front().base_review->threshold_reached);
    CHECK(plan.previous_end == 4);
    CHECK(plan.base_end == (fleet.sample().edge_id ? 7 : 6));
    CHECK(plan.distance_m == (fleet.sample().edge_id ? 9. : 8.));
    CHECK(plan.required.size() == 2 * (plan.base_end - plan.previous_end));
}

TEST_CASE("The three renewal triggers are independent and combine into a single proposal", "[extension]") {
    for (bool threshold : {false, true}) {
        for (bool request : {false, true}) {
            for (bool last : {false, true}) {
                CAPTURE(threshold, request, last);
                MotionFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {6, 0}}, {"C", {10, 0}}, {"D", {13, 0}}},
                                     .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"}}});
                if (threshold) fleet.on_edge(0, {2, 0});
                fleet.sample().extension_requested = request;
                const auto result = select_base(fleet, last ? nodes_only : periodic);
                REQUIRE(result.plans.size() == 1);
                const auto& review = result.motion.front().base_review;
                REQUIRE(review);
                CHECK(review->threshold_reached == threshold);
                CHECK(review->requested == request);
                CHECK(review->last_chance() == last);
                const bool due = threshold || request || last;
                CHECK(result.plans.front().decision == (due ? Decision::Extend : Decision::Keep));
                CHECK(result.plans.front().base_end == (due ? 2 : 1));
                CHECK(result.plans.front().required.size() == (due ? 2 : 0));
            }
        }
    }
}

TEST_CASE("Renew before the next node reaches the threshold without a base request", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    REQUIRE_FALSE(fleet.sample().extension_requested);
    const auto result = select_base(fleet, nodes_only);
    const auto& review = result.motion.front().base_review;
    REQUIRE(review);
    CHECK(review->remaining_m == 6.);
    CHECK(review->next_state_distance_m == 2.);
    CHECK_FALSE(review->threshold_reached);
    CHECK(review->threshold_ahead);
    CHECK_FALSE(review->last_chance());
    CHECK(review->due());
    CHECK(result.plans.front().decision == Decision::Extend);
    CHECK(result.plans.front().base_end == 5);
}

TEST_CASE("Advance renewal waits for the occupied stop to clear", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    fleet.context().occupied.push_back(location(10.).area);
    const auto held = select_base(fleet, nodes_only);
    REQUIRE(held.motion.front().base_review->threshold_ahead);
    CHECK(held.plans.front().required.empty());
    CHECK(held.plans.front().base_end == 4);
    fleet.context().occupied.clear();
    CHECK(select_base(fleet, nodes_only).plans.front().decision == Decision::Extend);
}

TEST_CASE("The next confirmed node can be enough even with no guaranteed edge observations", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(0);
    fleet.sample().speed_mps.reset();
    const auto result = select_base(fleet, nodes_only);
    REQUIRE(result.motion.front().base_review);
    CHECK_FALSE(result.motion.front().base_review->last_chance());
    CHECK_FALSE(result.motion.front().base_review->due());
    CHECK(result.plans.front().reason == FlowReason::BaseSufficient);
}

TEST_CASE("A request above the threshold cannot bypass an occupied stop or release it by time", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    fleet.sample().extension_requested = true;
    fleet.context().occupied.push_back(location(10.).area);
    const auto held = select_base(fleet, periodic);
    REQUIRE(held.plans.front().required.empty());
    CHECK(held.plans.front().previous_end == held.plans.front().base_end);
    CHECK(fleet.state.requested_base_ends.empty());
    complete(fleet, held, CommandOutcome::NotIssued);
    CHECK(fleet.state.requested_base_ends.at("R1") == 4);
    fleet.tick(4200ms);
    fleet.sample().extension_requested = false;
    const auto retry = select_base(fleet, periodic);
    CHECK(retry.plans.front().required.empty());
    complete(fleet, retry, CommandOutcome::NotIssued);

    SECTION("the confirmed opening suffices without another request") {
        fleet.context().occupied.clear();
        const auto granted = select_base(fleet, periodic);
        CHECK(granted.plans.front().decision == Decision::Extend);
        CHECK(granted.plans.front().base_end == 5);
        complete(fleet, granted, CommandOutcome::Accepted);
        CHECK(fleet.state.requested_base_ends.empty());
    }
    SECTION("an outdated observation blocks the retry") {
        fleet.context().occupied.clear();
        fleet.snapshot.now += 501ms;
        CHECK(choice(fleet, "R1", periodic).required.empty());
    }
    SECTION("a different revision does not inherit the request") {
        fleet.context().occupied.clear();
        ++fleet.execution().id.revision;
        fleet.tick(4400ms);
        fleet.sample().execution = fleet.execution().id;
        CHECK(choice(fleet, "R1", periodic).reason == FlowReason::BaseSufficient);
    }
}

TEST_CASE("A request must belong to a usable observation of the active order", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    fleet.sample().extension_requested = true;
    SECTION("another order") { fleet.sample().execution.order_id = "old"; }
    SECTION("another revision") { ++fleet.sample().execution.revision; }
    SECTION("stale") { fleet.snapshot.now += 501ms; }
    SECTION("disconnected") { fleet.sample().connected = false; }
    SECTION("unlocalized") { fleet.sample().localized = false; }
    SECTION("wrong visit") { fleet.sample().node_id = "C"; }
    SECTION("unconfirmed command") { fleet.execution().command_pending = true; }
    SECTION("mandatory operation") { fleet.execution().operations.push_back({"load", 4}); }
    const auto plan = choice(fleet, "R1", periodic);
    CHECK(plan.required.empty());
    CHECK(plan.base_end == 4);
}

TEST_CASE("The same request cannot extend twice even if a command limit shortened the first grant", "[extension]") {
    auto fleet = straight_road(3);
    fleet.sample().extension_requested = true;
    auto policy = periodic;
    policy.horizon->base_length_m = 12.;
    policy.max_new_edges = 1;
    const auto result = select_base(fleet, policy);
    REQUIRE(result.plans.front().base_end == 4);
    SECTION("acknowledged in the same execution revision") {
        complete(fleet, result, CommandOutcome::Accepted);
        fleet.execution().base_end = 4;
        const auto next = select_base(fleet, policy);
        CHECK(next.plans.front().reason == FlowReason::BaseSufficient);
        CHECK(next.plans.front().required.empty());
        fleet.tick(4200ms);
        CHECK(choice(fleet, "R1", policy).base_end == 5);
    }
    SECTION("outcome unknown") {
        complete(fleet, result, CommandOutcome::Unknown);
        const auto pending = select_base(fleet, policy);
        CHECK(pending.plans.front().reason == FlowReason::PendingCommand);
        CHECK(pending.plans.front().required.empty());
        REQUIRE(pending.reservations.robots.at("R1").route->pending);
        CHECK(pending.reservations.robots.at("R1").route->pending->end_visit == 4);
    }
}

TEST_CASE("All three triggers respect a blocked exit and its subsequent confirmed clearance", "[extension]") {
    auto fleet = straight_road(1);
    fleet.sample().extension_requested = true;
    fleet.context().first_blocked_edge = 1;
    const auto result = select_base(fleet, nodes_only);
    const auto& review = result.motion.front().base_review;
    REQUIRE(review);
    CHECK(review->requested);
    CHECK(review->threshold_reached);
    CHECK(review->last_chance());
    REQUIRE(result.plans.front().required.empty());
    complete(fleet, result, CommandOutcome::NotIssued);
    fleet.tick(4200ms);
    fleet.sample().extension_requested = false;
    fleet.context().first_blocked_edge.reset();
    CHECK(choice(fleet, "R1", nodes_only).base_end == 4);
}

TEST_CASE("Changing settings only affects new rights and never stacks grants at the same position", "[extension]") {
    auto fleet = straight_road();
    fleet.sample().extension_requested = true;
    for (const auto length : {6., 8.}) {
        const auto result = select_base(fleet, {.horizon = BaseHorizon{length, 4., 200ms}});
        CHECK(result.plans.front().base_end == 4);
        CHECK(result.plans.front().required.empty());
        CHECK(result.reservations.robots.at("R1").route->base_end == 4);
    }
    fleet.sample().extension_requested = false;
    fleet.at_node(1);
    CHECK(choice(fleet, "R1", periodic).decision == Decision::Keep);
    const AdmissionOptions earlier{.horizon = BaseHorizon{10., 6., 200ms}};
    CHECK(choice(fleet, "R1", earlier).base_end == 6);
}

TEST_CASE("A timer at the threshold can prompt a review but cannot advance a confirmed position", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    fleet.execution().max_observation_age = 10s;
    const auto before = select_base(fleet, periodic);
    CHECK(before.motion.front().review_at == 6s);
    CHECK(before.review_at == 4200ms);
    fleet.snapshot.now = 6s;
    CHECK(choice(fleet, "R1", periodic).reason == FlowReason::BaseSufficient);
}

TEST_CASE("Only the leader needs to report movement when the follower's request is still valid", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    fleet.route("R2", 5, 6, 1);
    fleet.sample().extension_requested = true;
    const auto held = select_base(fleet, periodic);
    REQUIRE(held.plans.front().required.empty());
    CHECK(held.plans.front().blocker == "R2");
    complete(fleet, held, CommandOutcome::NotIssued);
    fleet.tick(4100ms);
    fleet.sample().extension_requested = false;
    const auto waiting = select_base(fleet, periodic);
    REQUIRE(waiting.plans.front().required.empty());
    complete(fleet, waiting, CommandOutcome::NotIssued);

    const auto unchanged = fleet.sample();
    auto& leader = *fleet.snapshot.executions.back().observation;
    leader.observed_at = fleet.snapshot.now = 4200ms;
    ++leader.sequence;
    leader.visit = 1;
    leader.node_id = fleet.snapshot.robots.back().node_id = "G";
    const auto cleared = select_base(fleet, periodic);
    CHECK(cleared.motion.front().accepted == unchanged);
    CHECK(cleared.plans.front().decision == Decision::Extend);
    CHECK(cleared.plans.front().base_end == 5);
    CHECK(cleared.reservations.robots.at("R1").route->base_end == 4);
}

TEST_CASE("A discarded attempt cannot leave a request in the committed cycle", "[extension]") {
    auto fleet = straight_road();
    fleet.at_node(1);
    fleet.sample().extension_requested = true;
    const auto trial = select_base(fleet, periodic);
    REQUIRE(trial.plans.front().decision == Decision::Extend);
    complete(fleet, trial, ExecutionFeedback{trial.source, ApplicationStatus::Discarded});
    CHECK(fleet.state == PlanningState{});
    fleet.tick(4200ms);
    fleet.sample().extension_requested = false;
    CHECK(choice(fleet, "R1", periodic).decision == Decision::Keep);
}

TEST_CASE("The threshold may equal the target without extending a fully covered base", "[extension]") {
    auto fleet = straight_road();
    const AdmissionOptions policy{.horizon = BaseHorizon{8., 8., 200ms}};
    const auto result = select_base(fleet, policy);
    REQUIRE(result.motion.front().base_review);
    CHECK(result.motion.front().base_review->threshold_reached);
    CHECK(result.plans.front().reason == FlowReason::BaseSufficient);
    CHECK(result.plans.front().required.empty());
    fleet.at_node(1);
    CHECK(choice(fleet, "R1", policy).base_end == 5);
}

} // namespace
} // namespace traffic_planning_core::test
