#include "../support/AdmissionFixture.hpp"
#include "../support/DeadlockFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <limits>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A clear short extension does not require the robot's braking model", "[gap][admission]") {
    MotionFixture fleet;
    fleet.on_edge(0, {4.9, 0});
    SECTION("late observation before the boundary") {}
    SECTION("missing speed and braking data") {
        fleet.execution().braking.reset();
        fleet.sample().speed_mps.reset();
    }
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::Extend);
    CHECK(plan.base_end == 3);
    CHECK_FALSE(fleet.assess().base_needs_review);
}

TEST_CASE("A verified pocket can be used without braking data", "[gap][deadlock]") {
    auto fleet = exchange(with_pocket());
    for (auto& path : fleet.snapshot.executions) path.braking.reset();
    const auto cycle = cycle_of(fleet);
    CHECK(cycle.action == CycleAction::Yield);
    CHECK(cycle.edges == std::vector<std::string>{"ap"});
}

TEST_CASE("A local gap protects the swept lane in SIPP and during admission", "[gap][sipp]") {
    auto map = detour();
    map.nodes.push_back({"P", {1.5, 1.}});
    map.sections.push_back({"aisle", {"ab"}, TrafficMode::SameDirection, .5});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.add_idle("R2", "P", {1.5, 1.});
    const auto route = fleet.probe();
    REQUIRE(route);
    CHECK(route->edges == std::vector<std::string>{"ac", "cd"});
    const auto held = choice(fleet);
    CHECK(held.reason == FlowReason::Spacing);
    CHECK(held.base_end == 0);
    request_move(fleet, "R1", "D");
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::Reroute);
    CHECK(plan.edges == route->edges);
    CHECK(plan.base_end == 2);
}

TEST_CASE("The stricter fleet or section gap protects the last stop", "[gap][flow]") {
    for (const double local : {0., .2, .5}) {
        auto map = corridor();
        map.sections.front().minimum_gap_m = local;
        FlowFixture fleet(map);
        fleet.snapshot.minimum_robot_gap_m = .3;
        fleet.chain(2);
        // R2 at C can reach x = 6.42 including its 2 cm arrival tolerance.
        for (const double gap : {.25, .4, .55}) {
            CAPTURE(local, gap);
            fleet.moving(0, 6.42 + gap + .4, 0.);
            fleet.sample().status = MotionStatus::Interrupted;
            const auto checked = select_base(fleet);
            const auto required = std::max(.3, local);
            CHECK(checked.flow.sections[0].gaps.at(0).required_m == required);
            const auto& follower = checked.plans.at(1);
            CHECK(follower.previous_end == 1);
            if (gap < required) {
                CHECK(follower.reason == FlowReason::Spacing);
                CHECK(follower.blocker == "R1");
                CHECK(follower.base_end == 1);
                CHECK(follower.required.empty());
            } else {
                CHECK(follower.base_end == 2);
                REQUIRE_FALSE(follower.required.empty());
                CHECK(follower.required.back().minimum_gap_m == required);
            }
        }
    }
}

TEST_CASE("The stop range and protruding load consume real space before the gap", "[gap][flow]") {
    FlowFixture fleet;
    fleet.snapshot.minimum_robot_gap_m = .3;
    fleet.chain(2);
    fleet.moving(0, 7.46, 0.);
    CHECK(choice(fleet, "R2").base_end == 2);
    fleet.robot().geometry = loaded_robot();
    CHECK(choice(fleet, "R2").base_end == 1);
    fleet.moving(0, 7.48, 0.);
    CHECK(choice(fleet, "R2").base_end == 2);
    fleet.snapshot.executions[1].position_tolerance_m = .05;
    CHECK(choice(fleet, "R2").base_end == 1);
}

TEST_CASE("A loaded turn must clear an idle robot between the two nodes", "[gap][geometry]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {4, 4}}, {"P", {4, -1.25}}},
                       .edges = {{"ab", "A", "B", {{4, 0}}}}});
    fleet.add_idle("R2", "P", {4, -1.25});
    fleet.snapshot.minimum_robot_gap_m = .3;
    REQUIRE(fleet.probe("B"));
    CHECK(choice(fleet).base_end == 1);
    fleet.robot().geometry = loaded_robot();
    fleet.snapshot.minimum_robot_gap_m = 0.;
    REQUIRE(fleet.probe("B"));
    fleet.snapshot.minimum_robot_gap_m = .3;
    CHECK_FALSE(fleet.probe("B"));
    const auto plan = choice(fleet);
    CHECK(plan.reason == FlowReason::Spacing);
    CHECK(plan.required.empty());
}

TEST_CASE("A narrow pocket can fit the robot but leave too little room for the waiting lane", "[gap][deadlock]") {
    auto map = with_pocket();
    map.nodes.back().position = {0, 1.15};
    auto fleet = exchange(map);
    REQUIRE(cycle_of(fleet).action == CycleAction::Yield);
    fleet.snapshot.minimum_robot_gap_m = .5;
    CHECK(cycle_of(fleet).action == CycleAction::NeedsControl);
    fleet.snapshot.minimum_robot_gap_m = .1;
    CHECK(cycle_of(fleet).action == CycleAction::Yield);
}

TEST_CASE("Simultaneous starts cannot consume the same clearance twice", "[gap][pbs]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {8, 1}}, {"D", {4, 1}}},
                       .edges = {{"ab", "A", "B"}, {"cd", "C", "D"}}});
    start_from_rest(fleet, "B");
    fleet.add_idle("R2", "C", {8., 1.});
    fleet.snapshot.robots.back().geometry->heading_rad = 2 * quarter_turn_rad;
    request_move(fleet, "R2", "D");
    fleet.snapshot.minimum_robot_gap_m = .3;
    const auto separate = select_base(fleet);
    REQUIRE(separate.plans.at(0).base_end == 1);
    REQUIRE(separate.plans.at(1).base_end == 1);
    fleet.snapshot.minimum_robot_gap_m = .5;
    const auto close = select_base(fleet);
    REQUIRE(close.proposals.size() == 1);
    CHECK(close.proposals[0].members == std::vector<std::string>{"R1", "R2"});
    CHECK((close.plans.at(0).required.empty() || close.plans.at(1).required.empty()));
}

TEST_CASE("A changed fleet gap is applied even to retained and repeated observations", "[gap][reservations]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {2.5, 1.}});
    SippFixture fleet(map);
    fleet.add_idle("R2", "P", {2.5, 1.});
    fleet.snapshot.minimum_robot_gap_m = .3;
    REQUIRE(choice(fleet).base_end == 3);
    fleet.accept();
    fleet.snapshot.minimum_robot_gap_m = .5;
    SECTION("same position and sequence") {}
    SECTION("missing idle robot") { fleet.snapshot.robots.pop_back(); }
    const auto result = select_base(fleet);
    CHECK(result.reservations.robots.at("R2").occupancy->space.minimum_gap_m == .5);
    CHECK(result.plans.front().reason == FlowReason::Spacing);
    CHECK(result.plans.front().required.empty());
}

TEST_CASE("A stale leader cannot authorize a new approach at the last known gap", "[gap][flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.snapshot.minimum_robot_gap_m = .3;
    fleet.moving(0, 7.5, 1.);
    REQUIRE(choice(fleet, "R2").base_end == 2);
    fleet.accept();
    fleet.tick(4600ms);
    fleet.sample().observed_at = 4000ms;
    const auto held = choice(fleet, "R2");
    CHECK(held.decision == Decision::InsufficientData);
    CHECK(held.base_end == 1);
    CHECK(held.required.empty());
}

TEST_CASE("Invalid gaps fail before search or admission", "[gap][contract]") {
    SippFixture fleet;
    for (const auto gap : {-0.1, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
        CAPTURE(gap);
        fleet.snapshot.minimum_robot_gap_m = gap;
        CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidMotionLimits));
        CHECK(fleet.probe() == std::unexpected(PlanningError::InvalidMotionLimits));
        fleet.snapshot.minimum_robot_gap_m = 0.;
        fleet.snapshot.required_exits = {{"R1", 1, location(1.).area, gap}};
        CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidReservation));
        fleet.snapshot.required_exits.clear();
    }
}

TEST_CASE("Only profile clearance counts towards the fleet minimum", "[gap][geometry]") {
    auto profile = vehicle();
    profile.margins.clearance_m = .2;
    profile.margins.position_m = .05;
    const auto shape = make_footprint(profile, empty_robot()).value();
    const auto a = occupy(shape, {{0., 0.}, 0.}).value();
    const auto b = occupy(shape, {{1.65, 0.}, 0.}).value();
    CHECK(a.additional_gap_m(b, .1) == 0.);
    CHECK(a.additional_gap_m(b, .7) == Catch::Approx(.3));
    CHECK_FALSE(a.overlaps(b, .7));
    CHECK(b.overlaps(a, .8));
    CHECK(a.with_position_error(.1).overlaps(b, .7));
}

TEST_CASE("A tighter gap cannot release or shorten a pending command", "[gap][admission]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {6.5, 1.}});
    SippFixture fleet(map);
    fleet.execution().base_end = 1;
    fleet.execution().pending_extension = PendingExtension{"sent", 2};
    fleet.add_idle("R2", "P", {6.5, 1.});
    fleet.accept();
    fleet.execution().pending_extension.reset();
    fleet.snapshot.minimum_robot_gap_m = .5;
    const auto result = select_base(fleet);
    const auto& route = result.reservations.robots.at("R1").route;
    REQUIRE(route->pending);
    CHECK(route->pending->command_id == "sent");
    CHECK(route->pending->end_visit == 2);
    CHECK(route->base_end == 1);
    CHECK(result.plans.front().required.empty());
}

TEST_CASE("A required exit keeps the robot gap even if the contours do not overlap", "[gap][stop]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.snapshot.executions[1].edges.resize(2);
    fleet.moving(0, 7.8, 0.);
    fleet.snapshot.required_exits.push_back({"R1", 0, location(6., 1.).area});
    fleet.snapshot.minimum_robot_gap_m = .3;
    CHECK(choice(fleet, "R2").base_end == 2);
    SECTION("fleet limit") { fleet.snapshot.minimum_robot_gap_m = .5; }
    SECTION("stricter exit") { fleet.snapshot.required_exits[0].minimum_gap_m = .5; }
    const auto plan = choice(fleet, "R2");
    CHECK(plan.base_end == 1);
    CHECK(plan.reason == FlowReason::RequiredExit);
}

TEST_CASE("The final reservation batch also enforces a pure spacing conflict", "[gap][reservations]") {
    auto a = location(1., 0.);
    auto b = location(1., 1.);
    a.minimum_gap_m = .3;
    b.minimum_gap_m = .5;
    ReservationTable table;
    std::vector<SpaceRequest> proposals{{"R1", a}, {"R2", b}};
    auto conflict = table.check_batch(proposals);
    REQUIRE(conflict);
    CHECK(conflict->spacing_only);
    CHECK(conflict->protection == Protection::Requested);
    std::ranges::reverse(proposals);
    REQUIRE(table.check_batch(proposals));
    proposals.front().space.minimum_gap_m = .2;
    CHECK_FALSE(table.check_batch(proposals));
}

TEST_CASE("A parked pallet keeps the previous aisle gap until the whole tail clears it", "[gap][sipp]") {
    SippFixture fleet({.nodes = {{"A", {7, 1.1}}, {"B", {3, 1.1}}, {"C", {0, 0}}, {"D", {4, 0}},
                                 {"P", {4.6, 0}}},
                       .edges = {{"ab", "A", "B"}, {"cd", "C", "D"}},
                       .sections = {{"aisle", {"cd"}, TrafficMode::SameDirection, .5}}});
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.robot().geometry->heading_rad = 2 * quarter_turn_rad;
    fleet.add_idle("R2", "P", {4.6, 0.});
    fleet.snapshot.robots.back().geometry = loaded_robot();
    REQUIRE(fleet.table().robots.at("R2").occupancy->space.minimum_gap_m == .5);
    CHECK_FALSE(fleet.probe("B"));
    CHECK(choice(fleet).reason == FlowReason::Spacing);
    fleet.accept();
    CHECK_FALSE(fleet.probe("B"));
    auto& parked = *fleet.snapshot.robots.back().stationary;
    ++parked.sequence;
    parked.position.x = 4.8;
    REQUIRE(fleet.probe("B"));
    CHECK(choice(fleet).base_end == 1);
}

TEST_CASE("A configured horizon still checks the gap when speed and the braking profile are absent", "[gap]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.snapshot.minimum_robot_gap_m = .3;
    auto& path = fleet.snapshot.executions[1];
    path.braking.reset();
    fleet.moving(1, 2.95, 1.);
    path.observation->speed_mps.reset();
    const AdmissionOptions options{.horizon = BaseHorizon{8., 200ms}};
    fleet.moving(0, 7., 0.);
    const auto held = choice(fleet, "R2", options);
    CHECK(held.reason == FlowReason::Spacing);
    CHECK(held.base_end == 1);
    fleet.moving(0, 7.5, 0.);
    CHECK(choice(fleet, "R2", options).base_end == 2);
}

} // namespace
} // namespace traffic_planning_core::test
