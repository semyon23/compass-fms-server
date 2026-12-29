#include "../support/CycleFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

constexpr AdmissionOptions periodic{.horizon = BaseHorizon{8., 200ms}};
constexpr AdmissionOptions nodes_only{.horizon = BaseHorizon{8.}};

TEST_CASE("Only the first nine metres of a thirty metre forecast are granted", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 0);
    const auto result = select_base(fleet, periodic);
    const auto& plan = result.plans.front();
    CHECK(plan.reason == FlowReason::TargetDistance);
    CHECK(plan.base_end == 3);
    CHECK(plan.distance_m == 9.);
    CHECK(plan.edges == fleet.execution().edges);
    CHECK(plan.required.size() == 6);
    CHECK(result.flow.limits.at("R1").through == plan.base_end);
    CHECK(result.motion.front().visits.back().distance_m == 30.);
    CHECK(choice(fleet).base_end == 10);
}

TEST_CASE("Replanning from the same State does not stack new horizons", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 3);
    for (int i = 0; i < 3; ++i) {
        const auto result = select_base(fleet, periodic);
        const auto& kept = result.plans.front();
        CHECK(kept.decision == Decision::Keep);
        CHECK(kept.reason == FlowReason::BaseSufficient);
        CHECK(kept.base_end == 3);
        CHECK(kept.required.empty());
        complete(fleet, result, CommandOutcome::NotIssued);
        fleet.snapshot.now += 200ms;
    }
}

TEST_CASE("The horizon includes the untravelled part of the issued edge", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 3);
    fleet.on_edge(2, {7.6, 0});
    const auto result = select_base(fleet, periodic);
    REQUIRE(result.motion.front().extension_distance_m);
    CHECK(std::abs(*result.motion.front().extension_distance_m - 1.3) < 1e-9);
    CHECK(result.plans.front().decision == Decision::Keep);
    SECTION("travel leaves enough distance to brake but too little to wait one more State") {
        fleet.on_edge(2, {7.8, 0});
    }
    SECTION("age consumes the margin") { fleet.snapshot.now += 150ms; }
    SECTION("longer acceptance of the order") { fleet.execution().braking->extension_lead += 300ms; }
    SECTION("lower guaranteed braking with a load") { fleet.execution().braking->guaranteed_deceleration_mps2 = .7; }
    const auto renewed = choice(fleet, "R1", periodic);
    REQUIRE(renewed.decision == Decision::Extend);
    CHECK(renewed.previous_end == 3);
    CHECK(renewed.base_end == 6);
    CHECK(renewed.required.size() == 6);
    CHECK(renewed.distance_m > 10.);
    CHECK(renewed.distance_m < 11.);
}

TEST_CASE("Renewal counts distance from the reported position instead of the old boundary", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 3);
    fleet.on_edge(2, {6.5, 0});
    const auto extended = choice(fleet, "R1", {.horizon = BaseHorizon{8., 2s}});
    CHECK(extended.previous_end == 3);
    CHECK(extended.base_end == 5);
    CHECK(extended.distance_m == 8.5);
    CHECK(extended.required.size() == 4);
}

TEST_CASE("An indivisible long edge needs a downstream stop when State arrives only at nodes", "[horizon]") {
    MotionFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {15, 0}}, {"C", {18, 0}}, {"D", {24, 0}}},
                         .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"}}}, 0);
    CHECK(choice(fleet, "R1", periodic).distance_m == 15.);
    CHECK(choice(fleet, "R1", nodes_only).distance_m == 18.);
    fleet.execution().base_end = 1;
    CHECK(choice(fleet, "R1", periodic).decision == Decision::Keep);
    CHECK(choice(fleet, "R1", nodes_only).base_end == 2);
    fleet.execution().base_end = 0;
    fleet.execution().edges.resize(1);
    CHECK(choice(fleet, "R1", nodes_only).distance_m == 15.);
}

TEST_CASE("A small target still leaves time to renew before braking", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 0);
    const AdmissionOptions policy{.horizon = BaseHorizon{1., 1900ms}};
    // At 1 m/s the 1.1 m braking and delivery margin plus the next State consume the first 3 m.
    const auto first = select_base(fleet, policy);
    CHECK(first.motion.front().extension_distance_m == 3.);
    CHECK(first.plans.front().base_end == 2);
    fleet.execution().base_end = 2;
    CHECK(choice(fleet, "R1", policy).decision == Decision::Keep);
    fleet.at_node(1);
    CHECK(choice(fleet, "R1", policy).base_end == 3);
}

TEST_CASE("An existing boundary at the junction may be extended before the usual threshold", "[horizon]") {
    FlowFixture fleet(corridor(true));
    fleet.route("R1", 0, 10, 3);
    const auto result = select_base(fleet, periodic);
    CHECK(result.motion.front().visits.at(3).stop == StopReason::Junction);
    CHECK(result.plans.front().base_end == 4);
    fleet.context().first_blocked_edge = 3;
    CHECK(choice(fleet, "R1", periodic).required.empty());
}

TEST_CASE("The horizon never cuts a transition made of several transit points", "[horizon]") {
    auto map = timed_path();
    map.nodes[1].rules.usage = NodeUsage::Transit;
    map.nodes[2].rules.usage = NodeUsage::Transit;
    MotionFixture fleet(map, 0);
    CHECK(choice(fleet, "R1", periodic).base_end == 3);
    CHECK(choice(fleet, "R1", {2, periodic.horizon}).required.empty());
}

TEST_CASE("The horizon cannot override a shorter reachable stop or a hard limit", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 0);
    auto options = periodic;
    SECTION("destination") { fleet.execution().edges.resize(2); }
    SECTION("operation") { fleet.execution().operations.push_back({"pickup", 2}); }
    SECTION("blocked lane") { fleet.context().first_blocked_edge = 2; }
    SECTION("command size") { options.max_new_edges = 2; }
    CHECK(choice(fleet, "R1", options).base_end == 2);
}

TEST_CASE("A forbidden stopping position is skipped even at the target distance", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 0);
    fleet.context().no_stop_areas.push_back(rectangle(8.9, -.1, 9.1, .1));
    CHECK(choice(fleet, "R1", periodic).base_end == 4);
    fleet.context().first_blocked_edge = 3;
    CHECK(choice(fleet, "R1", periodic).base_end == 2);
}

TEST_CASE("A crossing can wait while there is enough approach left to renew", "[horizon]") {
    auto map = corridor();
    SECTION("junction") {
        map.nodes.push_back({"X", {6, -4}});
        map.edges.push_back({"XC", "X", "C"});
    }
    SECTION("intersecting lanes without a common node") {
        map.nodes.push_back({"S", {4.5, -4}});
        map.nodes.push_back({"N", {4.5, 4}});
        map.edges.push_back({"SN", "S", "N"});
    }
    FlowFixture fleet(map);
    fleet.route("R1", 0, 10, 0);
    const auto approach = choice(fleet, "R1", periodic);
    CHECK(approach.reason == FlowReason::BeforeCrossing);
    CHECK(approach.base_end == 1);
    fleet.execution().base_end = 1;
    CHECK(choice(fleet, "R1", periodic).decision == Decision::Keep);
    fleet.on_edge(0, {2, 0});
    CHECK(choice(fleet, "R1", periodic).base_end == 4);
}

TEST_CASE("Two nearby junctions require one continuous grant to the clear exit", "[horizon]") {
    auto map = corridor(true);
    map.nodes.push_back({"Y", {12, 4}});
    map.edges.push_back({"YE", "Y", "E"});
    FlowFixture fleet(map);
    fleet.route("R1", 0, 10, 2);
    fleet.on_edge(1, {5., 0});
    CHECK(choice(fleet, "R1", periodic).base_end == 5);
    CHECK(choice(fleet, "R1", {2, periodic.horizon}).base_end == 2);
    fleet.context().first_blocked_edge = 4;
    CHECK(choice(fleet, "R1", periodic).required.empty());
}

TEST_CASE("A missing observation cannot advance the boundary or erase issued rights", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 3);
    fleet.accept();
    fleet.tick(5s);
    fleet.on_edge(2, {8., 0});
    SECTION("no State") { fleet.execution().observation.reset(); }
    SECTION("stale") { fleet.sample().observed_at = 4s; }
    SECTION("disconnected") { fleet.sample().connected = false; }
    SECTION("history missing") { fleet.snapshot.recovery["R1"] = Reconciliation::MissingHistory; }
    const auto lost = select_base(fleet, periodic);
    CHECK(lost.plans.front().required.empty());
    CHECK(lost.plans.front().base_end == 3);
    CHECK(lost.reservations.robots.at("R1").route->base_end == 3);
}

TEST_CASE("A rejected or uncertain extension never becomes an accepted base", "[horizon]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 10, 3);
    fleet.on_edge(2, {8., 0});
    const auto initial = select_base(fleet, periodic);
    REQUIRE(initial.plans.front().base_end == 6);
    SECTION("rejected") {
        complete(fleet, initial, CommandOutcome::Rejected);
        const auto retry = choice(fleet, "R1", periodic);
        CHECK(retry.previous_end == 3);
        CHECK(retry.base_end == 6);
    }
    SECTION("unknown") {
        complete(fleet, initial, CommandOutcome::Unknown);
        const auto pending = select_base(fleet, periodic);
        CHECK(pending.plans.front().required.empty());
        const auto& route = pending.reservations.robots.at("R1").route;
        REQUIRE(route);
        REQUIRE(route->pending);
        CHECK(route->pending->end_visit == 6);
    }
}

TEST_CASE("Invalid base settings are rejected before planning", "[horizon]") {
    MotionFixture fleet;
    auto policy = periodic;
    SECTION("zero distance") { policy.horizon->target_m = 0.; }
    SECTION("infinite distance") { policy.horizon->target_m = std::numeric_limits<double>::infinity(); }
    SECTION("invalid distance") { policy.horizon->target_m = std::numeric_limits<double>::quiet_NaN(); }
    SECTION("no time") { policy.horizon->next_state = 0ms; }
    SECTION("negative time") { policy.horizon->next_state = -1ms; }
    auto result = fleet.planner.plan({fleet.environment, fleet.snapshot, fleet.state, {}, GroupSearchOptions{256}, policy});
    REQUIRE_FALSE(result);
    CHECK(result.error() == PlanningError::InvalidMotionLimits);
}

} // namespace
} // namespace traffic_planning_core::test
