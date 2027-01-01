#include "../support/CycleFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

const AdmissionOptions short_base{.horizon = BaseHorizon{2., 1., 200ms}};

TEST_CASE("A new order uses the measured start without enlarging later stops", "[stop][admission]") {
    SippFixture fleet(straight());
    start_from_rest(fleet, "B");
    auto& job = fleet.snapshot.movements.front();
    job.timing->idle_position_tolerance_m = .10;
    job.timing->start_position_tolerance_m = .30;
    fleet.robot().stationary->position = {.30, 0.};
    SECTION("inclusive boundary, real occupancy, separate destination envelope") {
        const auto result = select_base(fleet);
        const auto& plan = result.plans.at(0);
        REQUIRE(plan.decision == Decision::Start);
        REQUIRE(plan.base_end == 1);
        const auto& current = result.reservations.robots.at("R1").occupancy;
        REQUIRE(current);
        CHECK(current->space.area.project(0).maximum == Catch::Approx(.70));
        CHECK(plan.required.back().area.project(0).maximum == Catch::Approx(4.50));
    }
    SECTION("outside the circle despite both coordinates being within 30 cm") {
        fleet.robot().stationary->position.y = .001;
        CHECK(fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state}, job)
              == std::unexpected(PlanningError::InvalidArrival));
        CHECK(choice(fleet).required.empty());
    }
    SECTION("stale State cannot authorize the start") {
        fleet.snapshot.now += 1s;
        CHECK(choice(fleet).required.empty());
    }
    SECTION("zero requires the exact center") {
        job.timing->start_position_tolerance_m = 0.;
        CHECK(choice(fleet).required.empty());
        fleet.robot().stationary->position = {};
        CHECK(choice(fleet).decision == Decision::Start);
    }
}

TEST_CASE("A start radius never widens the map ellipse or shifts the corridor", "[stop][admission]") {
    auto map = straight();
    SECTION("rotated ellipse keeps its short axis and caps its long axis") {
        map.nodes.front().position_tolerance = PositionTolerance{.05, .6, 0.};
        const auto& start = map.nodes.front();
        const auto area = start.start_tolerance(.30);
        CHECK(area.contains(start.position, {0., .29}));
        CHECK_FALSE(area.contains(start.position, {0., .31}));
        CHECK_FALSE(area.contains(start.position, {.06, 0.}));
    }
    SECTION("corridor measured from the centre of the robot") {
        map.edges.front().corridor = EdgeCorridor{.12, .40, CorridorReference::Center};
    }
    SECTION("corridor measured from the contour") {
        map.edges.front().corridor = EdgeCorridor{.42, .65, CorridorReference::Contour};
    }
    SippFixture fleet(map);
    start_from_rest(fleet, "B");
    fleet.snapshot.movements.front().timing->start_position_tolerance_m = .30;
    REQUIRE(choice(fleet).decision == Decision::Start);
    fleet.robot().stationary->position = {.06, .20};
    CHECK(choice(fleet).required.empty());
}

TEST_CASE("The wider radius belongs only to visit zero of the recorded order", "[stop][admission]") {
    ExecutionState order;
    order.position_tolerance_m = .10;
    order.start_position_tolerance_m = .30;
    const Node node{"A", {0., 0.}};
    CHECK(order.at_node(0, node, {.29, 0.}));
    CHECK_FALSE(order.at_node(1, node, {.29, 0.}));
    order.start_position_tolerance_m.reset();
    CHECK_FALSE(order.at_node(0, node, {.29, 0.}));
}

TEST_CASE("A base cannot end where an accepted arrival would overlap a parked robot", "[stop][admission]") {
    for (bool loaded : {false, true}) {
        CAPTURE(loaded);
        auto map = straight();
        const double side = loaded ? .8 : .7;
        map.nodes.push_back({"Q", {4., side}});
        SippFixture fleet(map);
        fleet.execution().position_tolerance_m = .2;
        fleet.sample().position = Point{0., 0.};
        if (loaded) fleet.robot().geometry = loaded_robot();
        fleet.add_idle("R2", "Q", {4., side});

        const auto result = select_base(fleet, short_base);
        REQUIRE(result.motion.at(0).accepted);
        CHECK(result.plans.at(0).base_end == 0);
        CHECK(result.plans.at(0).required.empty());
        CHECK_FALSE(fleet.probe("B"));
    }
}

TEST_CASE("The stop between crossings uses the same tolerance during search and admission", "[stop][junction]") {
    auto map = timed_path();
    map.nodes.insert(map.nodes.end(), {{"W1", {4.2, -4}}, {"W2", {4.2, 4}},
                                       {"E1", {5.8, -4}}, {"E2", {5.8, 4}}});
    map.edges.insert(map.edges.end(), {{"west", "W1", "W2"}, {"east", "E1", "E2"}});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bc", "cd"}, 0);
    fleet.execution().position_tolerance_m = .2;
    fleet.sample().position = Point{0., 0.};

    const auto result = select_base(fleet, short_base);
    CHECK(result.motion.at(0).visits.at(1).stop == StopReason::Junction);
    CHECK(result.plans.at(0).base_end == 2);
    CHECK(choice(fleet, "R1", {1}).required.empty());
    CHECK_FALSE(fleet.probe("B"));
    CHECK_FALSE(fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state}, {"static", "R1", "B"}));
    REQUIRE(fleet.probe("C"));
}

TEST_CASE("A node-only arrival occupies exactly the area protected before departure", "[stop][reservations]") {
    for (double map_radius : {0., .1, .2, .3}) {
        CAPTURE(map_radius);
        auto map = straight();
        if (map_radius > 0) map.nodes.back().position_tolerance = PositionTolerance{map_radius, .05, 0.};
        SippFixture fleet(map);
        fleet.execution().position_tolerance_m = .2;
        fleet.sample().position = Point{0., 0.};

        const auto result = select_base(fleet, short_base);
        REQUIRE(result.plans.at(0).base_end == 1);
        const auto& stop = result.plans.at(0).required.back().area;
        CHECK(stop.project(0).maximum == Catch::Approx(4.4 + std::max(map_radius, .2)));
        const auto timed = fleet.probe("B");
        REQUIRE(timed);
        REQUIRE(timed->geometry);
        CHECK(timed->geometry->at_goal == stop);
        complete(fleet, result, CommandOutcome::Accepted);
        fleet.execution().base_end = 1;
        fleet.advance(4100ms);
        fleet.at_node(1);
        const auto arrived = fleet.records();
        REQUIRE(arrived.occupancy);
        REQUIRE(arrived.occupancy->confirmed);
        CHECK(arrived.occupancy->space.area == stop);
    }
}

TEST_CASE("A measured arrival refines occupancy without counting its tolerance twice", "[stop][reservations]") {
    SippFixture fleet(straight());
    fleet.execution().position_tolerance_m = .2;
    const auto initial = select_base(fleet);
    REQUIRE(initial.plans.at(0).base_end == 1);
    const auto& stop = initial.plans.at(0).required.back().area;
    complete(fleet, initial, CommandOutcome::Accepted);
    fleet.execution().base_end = 1;
    fleet.advance(4100ms);
    fleet.at_node(1);
    fleet.sample().position = Point{4., .15};

    const auto arrived = fleet.records();
    REQUIRE(arrived.occupancy);
    REQUIRE(arrived.occupancy->confirmed);
    const auto& measured = arrived.occupancy->space.area;
    CHECK(measured.project(quarter_turn_rad).maximum == Catch::Approx(.45));
    CHECK(measured.project(quarter_turn_rad).maximum <= stop.project(quarter_turn_rad).maximum);
    const auto next = fleet.probe("B");
    REQUIRE(next);
    REQUIRE(next->geometry);
    CHECK(next->geometry->at_goal == measured);
}

TEST_CASE("A crossing beyond the prepared neighbourhood still protects a wide arrival", "[stop][junction]") {
    auto map = straight();
    map.nodes.insert(map.nodes.end(), {{"S", {2.65, -4}}, {"N", {2.65, 4}}});
    map.edges.push_back({"sn", "S", "N"});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.sample().position = Point{0., 0.};
    const auto& graph = fleet.environment.network();
    REQUIRE(graph.nodes.at("B").crossing_paths.empty());
    REQUIRE(choice(fleet).base_end == 1);

    fleet.execution().position_tolerance_m = .7;
    CHECK(fleet.assess().visits.at(1).stop == StopReason::Junction);
    CHECK(choice(fleet).required.empty());
    CHECK_FALSE(fleet.probe("B"));
    CHECK_FALSE(fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state}, {"static", "R1", "B"}));
}

TEST_CASE("A first order protects its execution tolerance before leaving the parking place", "[stop][admission]") {
    auto map = straight();
    map.nodes.push_back({"Q", {4., .7}});
    SippFixture fleet(map);
    start_from_rest(fleet, "B");
    auto& job = fleet.snapshot.movements.front();
    job.timing->idle_position_tolerance_m = .2;

    SECTION("only the confirmed start has a measured position") {
        const auto result = select_base(fleet);
        const auto& plan = result.plans.at(0);
        REQUIRE(plan.decision == Decision::Start);
        REQUIRE(plan.base_end == 1);
        const auto& stop = plan.required.back().area;
        CHECK(stop.project(0).maximum == Catch::Approx(4.6));
        const auto& route = result.proposals.at(0).routes.at("R1").route;
        REQUIRE(route.geometry);
        CHECK(route.geometry->at_goal == stop);
        CHECK(result.reservations.robots.at("R1").occupancy->space.area.project(0).maximum == Catch::Approx(.4));
    }
    SECTION("a parked neighbour prevents the start") {
        fleet.add_idle("R2", "Q", {4., .7});
        CHECK(choice(fleet).required.empty());
    }
    SECTION("invalid tolerance cannot reduce the protected area") {
        job.timing->idle_position_tolerance_m = -.1;
        CHECK(fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state}, job)
              == std::unexpected(PlanningError::InvalidMotionLimits));
        CHECK(choice(fleet).required.empty());
    }
}

TEST_CASE("The end of the issued base is also the protected start of the next search", "[stop][sipp]") {
    SippFixture fleet;
    fleet.execution().base_end = 1;
    fleet.execution().position_tolerance_m = .2;
    fleet.sample().position = Point{0., 0.};
    const auto records = fleet.records();
    const auto route = fleet.probe("D");
    REQUIRE(route);
    REQUIRE(route->schedule);
    REQUIRE_FALSE(route->schedule->reservations.empty());
    const auto& start = route->schedule->reservations.front().space;
    REQUIRE(uses(start, NodeUse{"B"}));
    CHECK(start.area == records.committed.back().space.area);
    CHECK(start.area.project(0).maximum == Catch::Approx(5.6));
}

TEST_CASE("An occupied stop leaves the last safe boundary available", "[stop][admission]") {
    auto map = timed_path();
    map.nodes.push_back({"Q", {8., .7}});
    SippFixture fleet(map);
    fleet.execution().position_tolerance_m = .2;
    fleet.sample().position = Point{0., 0.};
    fleet.add_idle("R2", "Q", {8., .7});
    const auto first = select_base(fleet);
    REQUIRE(first.plans.at(0).base_end == 1);
    complete(fleet, first, CommandOutcome::Accepted);
    fleet.execution().base_end = 1;
    fleet.advance(5100ms);
    fleet.at_node(1);
    auto& parked = *fleet.snapshot.robots.at(1).stationary;
    ++parked.sequence;
    parked.observed_at = fleet.snapshot.now;
    const auto held = choice(fleet);
    CHECK(held.base_end == 1);
    CHECK(held.required.empty());
}

TEST_CASE("A forbidden stop does not close an otherwise clear through route", "[stop][geometry]") {
    auto map = timed_path();
    map.zones.push_back({"wall", ZoneKind::Blocked, rectangle(4.9, .45, 5.1, .6)});
    SippFixture fleet(map);
    fleet.execution().position_tolerance_m = .2;
    const auto fixed = [&](std::string goal) {
        return fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state},
                                            {"static", "R1", std::move(goal)});
    };
    CHECK_FALSE(fixed("B"));
    CHECK_FALSE(fleet.probe("B"));
    CHECK(fleet.assess().visits.at(1).stop == StopReason::ConflictArea);
    REQUIRE(fixed("C"));
    REQUIRE(fleet.probe("C"));
    CHECK(choice(fleet, "R1", short_base).base_end == 2);
}

TEST_CASE("An explicit map tolerance does not relax the arrival check", "[stop][motion]") {
    auto map = straight();
    map.nodes.back().position_tolerance = PositionTolerance{.3, .3, 0.};
    SippFixture fleet(map);
    fleet.execution().base_end = 1;
    fleet.execution().position_tolerance_m = .1;
    fleet.at_node(1);
    fleet.sample().position = Point{4., .2};
    const auto report = fleet.assess();
    CHECK_FALSE(report.accepted);
    CHECK(report.issue == MotionIssue::UncertainPosition);
}

TEST_CASE("Two simultaneous starts account for both arrival ranges in the group decision", "[stop][admission][pbs]") {
    for (double gap : {.015, .025}) {
        CAPTURE(gap);
        const double side = .6 + gap;
        SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"Q", {8, side}}, {"D", {4, side}}},
                           .edges = {{"ab", "A", "B"}, {"qd", "Q", "D"}}});
        start_from_rest(fleet, "B");
        fleet.add_idle("R2", "Q", {8., side});
        fleet.snapshot.robots.back().geometry->heading_rad = 2 * quarter_turn_rad;
        fleet.snapshot.movements.front().timing->idle_position_tolerance_m = .01;
        const auto timing = fleet.snapshot.movements.front().timing;
        fleet.snapshot.movements.push_back({"move-R2", "R2", "D", timing});

        const auto result = select_base(fleet);
        REQUIRE(result.plans.size() == 2);
        const auto& left = result.plans.front();
        const auto& right = result.plans.back();
        if (gap < .02) {
            REQUIRE(result.proposals.size() == 1);
            CHECK(result.proposals.front().members == std::vector<std::string>{"R1", "R2"});
            CHECK((left.required.empty() || right.required.empty()));
        } else {
            REQUIRE(left.base_end == 1);
            REQUIRE(right.base_end == 1);
            CHECK_FALSE(left.required.back().area.overlaps(right.required.back().area));
        }
    }
}

} // namespace
} // namespace traffic_planning_core::test
