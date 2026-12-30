#include "../support/AdmissionFixture.hpp"
#include "coordination/GroupSearch.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture departure_chain(double penalty = 0.) {
    NetworkDefinition road;
    for (int i = 0; i <= 16; ++i) {
        const auto node = std::to_string(i);
        road.nodes.push_back({node, {2.4 * i, 0}});
        if (i) road.edges.push_back({"e" + node, std::to_string(i - 1), node});
    }
    road.edges.front().cost = penalty;
    SippFixture fleet(road);
    const auto braking = fleet.execution().braking;
    fleet.snapshot.executions.clear();
    fleet.snapshot.robots.clear();
    for (int i = 0; i < 5; ++i) {
        const auto id = "R" + std::to_string(i + 1);
        const auto& start = road.nodes.at(3 * i);
        fleet.add_idle(id, start.id, start.position);
        request_move(fleet, id, std::to_string(3 * i + 4));
        fleet.snapshot.movements.back().timing->idle_braking = braking;
    }
    return fleet;
}

struct DepartureChecks {
    std::vector<std::size_t> sizes;

    GroupProposal run(const SippFixture& fleet, std::size_t budget, std::size_t allowed) {
        auto parked = fleet.snapshot;
        parked.movements.clear();
        const auto live = fleet.planner.plan({fleet.environment, parked, fleet.state}).value().reservations;
        const PlanningRequest request{fleet.environment, fleet.snapshot, fleet.state, {},
                                      GroupSearchOptions{budget, 1s, {}, true}, AdmissionOptions{}};
        std::vector<coordination::Job> jobs;
        for (const auto& movement : fleet.snapshot.movements) {
            const auto& robots = fleet.snapshot.robots;
            const auto robot = std::ranges::find(robots, movement.robot_id, &RobotState::robot_id);
            REQUIRE(robot != robots.end());
            jobs.push_back({movement, *robot, &fleet.environment.profiles().at("fork")});
        }
        const auto check = [&](const GroupProposal& trial, std::span<const coordination::Departure> exits) {
            sizes.push_back(trial.routes.size());
            CHECK(exits.size() + 1 == trial.routes.size());
            CHECK(std::ranges::is_sorted(exits, {}, &coordination::Departure::follower));
            for (const auto& exit : exits) {
                CHECK(trial.routes.contains(exit.leader));
                CHECK(trial.routes.contains(exit.follower));
                CHECK(exit.through == 1);
            }
            return trial.routes.size() <= allowed;
        };
        const auto groups = coordination::coordinate(request, live, {}, jobs, check).value();
        REQUIRE(groups.size() == 1);
        return groups.front();
    }
};

TEST_CASE("A lossless departure chain needs only one joint departure check", "[pbs][departures]") {
    const auto fleet = departure_chain();
    DepartureChecks checks;
    const auto group = checks.run(fleet, 5, 5);
    CHECK(checks.sizes == std::vector<std::size_t>{5});
    CHECK(group.branches == 5);
    CHECK_FALSE(group.limited);
    CHECK(group.routes.size() == 5);
    CHECK(group.cost == GroupCost{});
    CHECK(group.alternatives.empty());
    CHECK(disjoint(group));
}

TEST_CASE("An allowed chain with a route penalty still compares the shorter options", "[pbs][departures]") {
    const auto fleet = departure_chain(2.);
    DepartureChecks checks;
    const auto group = checks.run(fleet, 5, 5);
    CHECK(checks.sizes == std::vector<std::size_t>{5, 2, 3, 4});
    CHECK(group.cost.penalty_seconds == 2.);
    CHECK(group.routes.size() == 5);
    CHECK(group.alternatives.empty());
}

TEST_CASE("A rejected departure restores the same leader and routes regardless of input order", "[pbs][departures]") {
    auto fleet = departure_chain();
    DepartureChecks first;
    const auto expected = first.run(fleet, 5, 3);
    std::ranges::reverse(fleet.snapshot.movements);
    std::ranges::rotate(fleet.snapshot.robots, fleet.snapshot.robots.begin() + 2);
    DepartureChecks reordered;
    CHECK(reordered.run(fleet, 5, 3) == expected);
    CHECK(reordered.sizes == first.sizes);
}

TEST_CASE("A rejected chain falls back to checked prefixes in their original order", "[pbs][departures]") {
    const auto fleet = departure_chain();
    for (std::size_t allowed = 1; allowed < 5; ++allowed) {
        CAPTURE(allowed);
        DepartureChecks checks;
        const auto group = checks.run(fleet, 5, allowed);
        CHECK(checks.sizes == std::vector<std::size_t>{5, 2, 3, 4});
        CHECK_FALSE(group.limited);
        CHECK(group.branches == 5);
        CHECK(group.routes.size() == allowed);
        CHECK(group.routes.contains("R5"));
        CHECK_FALSE(group.routes.contains("R1"));
        CHECK(disjoint(group));
    }
}

TEST_CASE("Stopping at the branch limit still checks the partial chain", "[pbs][departures]") {
    const auto fleet = departure_chain();
    DepartureChecks checks;
    const auto group = checks.run(fleet, 4, 3);
    CHECK(checks.sizes == std::vector<std::size_t>{2, 3, 4});
    CHECK(group.limited);
    CHECK(group.branches == 4);
    CHECK(group.routes.size() == 3);
    CHECK(group.routes.contains("R3"));
    CHECK_FALSE(group.routes.contains("R2"));
}

TEST_CASE("A chain cannot use an unconfirmed departure to extend another base", "[pbs][departures][admission]") {
    auto fleet = departure_chain();
    SECTION("only the front robot receives the full path even without a braking profile") {
        fleet.snapshot.movements[2].timing->idle_braking.reset();
        const auto result = select_base(fleet);
        REQUIRE(result.plans.size() == 5);
        for (const auto& plan : result.plans) {
            CHECK(plan.decision == Decision::Start);
            CHECK(plan.base_end == (plan.robot_id == "R5" ? 4 : 2));
        }
    }
    SECTION("R3 cannot stop before R4 clears its starting point") {
        auto& context = *fleet.snapshot.movements[2].timing->idle_surroundings;
        context.no_stop_areas.push_back(rectangle(16., -1., 20., 1.));
        const auto result = select_base(fleet);
        REQUIRE(result.proposals.size() == 1);
        const auto& routes = result.proposals.front().routes;
        REQUIRE(routes.size() == 3);
        CHECK(routes.contains("R3"));
        CHECK(routes.contains("R4"));
        CHECK(routes.contains("R5"));
        REQUIRE(result.plans.size() == 5);
        for (const auto& plan : result.plans) {
            if (plan.robot_id == "R4" || plan.robot_id == "R5") CHECK(plan.decision == Decision::Start);
            else CHECK(plan.required.empty());
        }
    }
}

TEST_CASE("PBS is an explicit proposal without a grant or an installed order", "[pbs][contract]") {
    auto fleet = cross_traffic();
    fleet.accept();
    const auto before = fleet.state;
    const auto live = fleet.plan().value();
    request_move(fleet, "R1", "E");
    request_move(fleet, "R2", "N");
    CHECK(fleet.plan() == std::unexpected(PlanningError::RoutingUnavailable));
    const auto result = coordinate(fleet).value();
    REQUIRE(result.proposals.size() == 1);
    const auto& group = result.proposals.front();
    REQUIRE_FALSE(group.failure);
    CHECK(group.members == Groups::value_type{"R1", "R2"});
    REQUIRE(group.order.size() == 1);
    CHECK(group.order.front().before == Passage{"R1", 1, true, "we"});
    CHECK(group.order.front().after == Passage{"R2", 1, true, "sn"});
    CHECK(group.routes.at("R1").request_id == "move-R1");
    CHECK(group.routes.at("R1").loss == 0ms);
    CHECK(group.routes.at("R2").loss == 6s);
    CHECK(group.routes.at("R2").free_travel == 6s);
    CHECK(group.cost.waiting == 6s);
    CHECK(group.cost.total_loss == 6s);
    CHECK(group.cost.worst_loss == 6s);
    CHECK(disjoint(group));
    CHECK(result.reservations == live.reservations);
    CHECK(result.conflicts == live.conflicts);
    CHECK(result.motion == live.motion);
    CHECK(result.plans.empty());
    CHECK(fleet.state == before);
    const auto next = fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Applied}).value();
    CHECK(next.reservations == live.reservations);
    CHECK(next.reservations.robots.at("R1").route->base_end == 0);
}

TEST_CASE("Independent first paths ignore the two replaceable forecasts but not their issued prefixes", "[pbs]") {
    auto fleet = pbs_crossing();
    fleet.snapshot.executions.back().base_end = 1;
    const auto result = coordinate(fleet).value();
    const auto& group = result.proposals.at(0);
    REQUIRE_FALSE(group.failure);
    CHECK(group.order.empty());
    const auto& follower = group.routes.at("R1");
    CHECK(follower.loss == 6s);
    CHECK(follower.route.schedule->dependencies.front().owner == "R2");
    CHECK(follower.route.schedule->dependencies.front().protection == Protection::Committed);
    CHECK(group.routes.at("R2").route.schedule->start_visit == 1);
    CHECK(group.routes.at("R2").route.edges.empty());
    CHECK(result.reservations.robots.at("R2").route->base_end == 1);
    CHECK(result.plans.empty());
}

TEST_CASE("Simultaneous requests are deterministic under input permutation and repeated probes", "[pbs]") {
    auto fleet = pbs_crossing();
    const auto original = coordinate(fleet).value().proposals;
    std::ranges::reverse(fleet.snapshot.movements);
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.executions);
    CHECK(coordinate(fleet)->proposals == original);
    CHECK(coordinate(fleet)->proposals == original);
}

TEST_CASE("Incomplete and ambiguous group requests are rejected as input errors", "[pbs]") {
    auto fleet = pbs_crossing();
    auto& request = fleet.snapshot.movements.back();
    SECTION("same request ID") { request.request_id = "move-R1"; }
    SECTION("empty request ID") { request.request_id.clear(); }
    SECTION("two requests for one robot") { request.robot_id = "R1"; }
    SECTION("missing timing") { request.timing.reset(); }
    CHECK(coordinate(fleet) == std::unexpected(PlanningError::InvalidGroupRequest));
}

TEST_CASE("An unknown robot and a negative switching margin are explicit errors", "[pbs]") {
    auto fleet = pbs_crossing();
    CHECK(coordinate(fleet, 10, -1ms) == std::unexpected(PlanningError::InvalidGroupRequest));
    fleet.snapshot.movements.front().robot_id = "lost";
    CHECK(coordinate(fleet) == std::unexpected(PlanningError::UnknownRobot));
}

TEST_CASE("An empty cycle with PBS enabled needs neither a proposal nor a movement decision", "[pbs]") {
    const auto fleet = cross_traffic();
    const auto result = coordinate(fleet).value();
    CHECK(result.proposals.empty());
    CHECK(result.plans.empty());
    CHECK(result.conflicts == fleet.plan()->conflicts);
}

TEST_CASE("An uncertain extension blocks dependent proposals without releasing the command", "[pbs]") {
    auto fleet = pbs_crossing();
    fleet.snapshot.executions.back().pending_extension = PendingExtension{"sent", 1};
    const auto result = coordinate(fleet).value();
    REQUIRE(result.proposals.size() == 1);
    CHECK(result.proposals.front().failure.has_value());
    CHECK(result.proposals.front().routes.empty());
    CHECK(result.reservations.robots.at("R2").route->pending->command_id == "sent");
    CHECK(result.reservations.robots.at("R2").committed.back().pending_command == "sent");
}

TEST_CASE("Lost localization with unknown bounds prevents a joint proposal", "[pbs]") {
    auto fleet = pbs_crossing();
    fleet.snapshot.executions.back().observation.reset();
    const auto group = proposal(fleet);
    CHECK(group.failure == PlanningError::InsufficientData);
    CHECK(group.routes.empty());
    CHECK(group.order.empty());
}

TEST_CASE("A passive parked robot remains protected and receives no job from PBS", "[pbs]") {
    SippFixture fleet(straight());
    fleet.add_idle("R2", "B", {4, 0});
    request_move(fleet, "R1", "B");
    const auto group = proposal(fleet);
    CHECK(group.members == std::vector<std::string>{"R1", "R2"});
    CHECK(group.failure == PlanningError::RouteBlocked);
    CHECK(group.routes.empty());
    CHECK(fleet.snapshot.movements.size() == 1);
}

TEST_CASE("Control may supply timed goals for two idle robots", "[pbs]") {
    auto fleet = cross_traffic();
    fleet.snapshot.executions.clear();
    fleet.snapshot.robots[0].stationary = StationaryObservation{1, 0ms, 1s, {-3, 0}};
    fleet.snapshot.robots[1].stationary = StationaryObservation{1, 0ms, 1s, {0, -3}};
    request_move(fleet, "R1", "E");
    request_move(fleet, "R2", "N");
    const auto group = proposal(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.cost.total_loss == 6s);
    CHECK(group.routes.size() == 2);
    CHECK(disjoint(group));
}

TEST_CASE("Search budgets distinguish a partial branch from a checked incumbent", "[pbs][budget]") {
    auto fleet = pbs_crossing();
    for (std::size_t n : {0, 1, 2, 3}) {
        CAPTURE(n);
        const auto group = proposal(fleet, n);
        CHECK(group.branches == n);
        CHECK(group.limited == (n < 3));
        if (n < 2) {
            CHECK(group.failure == PlanningError::SearchLimitReached);
            CHECK(group.routes.empty());
            CHECK(group.order.empty());
        } else {
            CHECK_FALSE(group.failure);
            CHECK(group.routes.size() == 2);
            CHECK(disjoint(group));
        }
    }
}

TEST_CASE("A low-level search limit never masquerades as an impossible route", "[pbs][budget]") {
    const auto fleet = pbs_crossing();
    const auto group = coordinate(fleet, 40, 0ms, 0).value().proposals.at(0);
    CHECK(group.limited);
    CHECK(group.failure == PlanningError::SearchLimitReached);
    CHECK(group.routes.empty());
}

TEST_CASE("Both crossing orders can miss the time window even though either route alone fits", "[pbs]") {
    auto fleet = pbs_crossing();
    for (auto& movement : fleet.snapshot.movements) movement.timing->latest_arrival = 11999ms;
    const auto group = proposal(fleet);
    CHECK_FALSE(group.limited);
    CHECK(group.failure == PlanningError::NoCompatibleSchedule);
    CHECK(group.routes.empty());
    CHECK(group.order.empty());
    fleet.snapshot.movements.front().timing->latest_arrival = 12s;
    const auto selected = proposal(fleet);
    CHECK_FALSE(selected.failure);
    CHECK(selected.order.at(0).before.robot_id == "R2");
}

TEST_CASE("A failed group cannot consume the branch budget of an independent robot", "[pbs]") {
    auto map = straight();
    map.nodes.insert(map.nodes.end(), {{"C", {0, 10}}, {"D", {4, 10}}});
    map.edges.push_back({"cd", "C", "D"});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.add_idle("R2", "B", {4, 0});
    fleet.set_path("R3", "C", {"cd"}, 0);
    request_move(fleet, "R1", "B");
    request_move(fleet, "R3", "D");
    const auto groups = coordinate(fleet, 1).value().proposals;
    REQUIRE(groups.size() == 2);
    CHECK(groups[0].failure == PlanningError::RouteBlocked);
    CHECK_FALSE(groups[1].failure);
    CHECK(groups[1].routes.at("R3").loss == 0ms);
    CHECK(groups[1].branches == 1);
}

} // namespace
} // namespace traffic_planning_core::test
