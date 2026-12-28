#include "../support/PbsFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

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
