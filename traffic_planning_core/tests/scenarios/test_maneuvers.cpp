#include "../support/PbsFixture.hpp"
#include "coordination/ManeuverDetector.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture crossing_with_node() {
    SippFixture fleet({.nodes = {{"W", {-4, 0}}, {"E", {4, 0}}, {"X", {0, 0}}, {"S", {0, -3}}, {"N", {0, 3}}},
                       .edges = {{"wx", "W", "X"}, {"xe", "X", "E"}, {"sx", "S", "X"}, {"xn", "X", "N"}}});
    fleet.set_path("R1", "W", {"wx", "xe"}, 0);
    fleet.set_path("R2", "S", {"sx", "xn"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    request_move(fleet, "R1", "E");
    request_move(fleet, "R2", "N");
    return fleet;
}

TEST_CASE("A crossing with an explicit node needs one decision for entry, node and exit", "[pbs][maneuver]") {
    auto fleet = crossing_with_node();
    SECTION("normal input") {}
    SECTION("permuted input") {
        std::ranges::reverse(fleet.snapshot.movements);
        std::ranges::reverse(fleet.snapshot.executions);
        std::ranges::reverse(fleet.snapshot.robots);
    }
    const auto group = proposal(fleet, 3);
    REQUIRE_FALSE(group.failure);
    CHECK_FALSE(group.limited);
    CHECK(group.branches == 3);
    REQUIRE(group.order.size() == 1);
    CHECK(group.order.front().before.robot_id == "R2");
    REQUIRE(group.queue.size() == 1);
    CHECK(group.queue.front().countable);
    CHECK(group.cost.total_loss == 6s);
    const auto& route = *group.routes.at("R1").route.schedule;
    CHECK(route.visits.front().departure == 6s);
    CHECK(route.visits.at(1).arrival == route.visits.at(1).departure);
    CHECK(disjoint(group));
}

TEST_CASE("A crossing honors the mission priority and still checks the exit", "[pbs][maneuver]") {
    auto fleet = crossing_with_node();
    fleet.snapshot.movements.front().priority = MissionPriority::High;
    const auto group = proposal(fleet, 3);
    REQUIRE_FALSE(group.failure);
    REQUIRE(group.queue.size() == 1);
    CHECK(group.queue.front().reason == QueueReason::Mission);
    CHECK(group.queue.front().first.passage.robot_id == "R1");
    CHECK(group.routes.at("R2").route.schedule->visits.front().departure == 8s);
    CHECK(disjoint(group));
}

TEST_CASE("An unresolvable crossing never yields a partial time window", "[pbs][maneuver]") {
    auto fleet = crossing_with_node();
    for (auto& move : fleet.snapshot.movements) move.timing->latest_arrival = 10s;
    const auto group = proposal(fleet, 3);
    CHECK(group.failure == PlanningError::NoCompatibleSchedule);
    CHECK_FALSE(group.limited);
    CHECK(group.routes.empty());
}

TEST_CASE("One opposing pass spans the narrow section and clears the far exit", "[pbs][maneuver]") {
    SippFixture fleet({.nodes = {{"L", {-4, 0}}, {"A", {0, 0}}, {"B", {4, 0}}, {"C", {8, 0}},
                                {"D", {12, 0}}, {"R", {16, 0}}, {"F", {12, 4}}, {"G", {0, 4}}},
                       .edges = {{"la", "L", "A"}, {"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"},
                                 {"df", "D", "F"}, {"rd", "R", "D"}, {"dc", "D", "C"}, {"cb", "C", "B"},
                                 {"ba", "B", "A"}, {"ag", "A", "G"}}});
    fleet.set_path("R1", "L", {"la", "ab", "bc", "cd", "df"}, 0);
    fleet.set_path("R2", "R", {"rd", "dc", "cb", "ba", "ag"}, 0);
    request_move(fleet, "R1", "F");
    request_move(fleet, "R2", "G");
    const auto group = proposal(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK_FALSE(group.limited);
    REQUIRE(group.order.size() == 1);
    const auto& order = group.order.front();
    const auto& leader = *group.routes.at(order.before.robot_id).route.schedule;
    const auto& follower = *group.routes.at(order.after.robot_id).route.schedule;
    CHECK(leader.visits.back().arrival == 20s);
    CHECK(follower.visits.front().departure == leader.visits.back().arrival);
    CHECK(group.cost.total_loss == 20s);
    CHECK(disjoint(group));
}

TEST_CASE("After a merge each approach opens when the leader clears that part", "[pbs][maneuver]") {
    SippFixture fleet({.nodes = {{"W", {-3, 0}}, {"S", {0, -10}}, {"X", {0, 0}}, {"Y", {4, 0}},
                                {"E", {11, 0}}, {"N", {4, 4}}},
                       .edges = {{"wx", "W", "X"}, {"sx", "S", "X"}, {"xy", "X", "Y"},
                                 {"ye", "Y", "E"}, {"yn", "Y", "N"}}});
    fleet.set_path("R1", "W", {"wx", "xy", "ye"}, 0);
    fleet.set_path("R2", "S", {"sx", "xy", "yn"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    request_move(fleet, "R1", "E");
    request_move(fleet, "R2", "N");
    const auto group = proposal(fleet);
    REQUIRE_FALSE(group.failure);
    REQUIRE(disjoint(group));
    coordination::Paths paths;
    for (const auto& [id, route] : group.routes) paths[id] = std::make_shared<RouteEstimate>(route.route);
    const PassageOrder merge{{"R1", 3, true, "ye"}, {"R2", 2, true, "xy"}};
    const auto maneuver = coordination::detect_maneuver(paths, merge);
    REQUIRE(maneuver.clearances.size() == 2);
    CHECK(maneuver.clearances.front() == merge);
    CHECK(maneuver.clearances.back() == PassageOrder{{"R1", 2, true, "xy"}, {"R2", 1, true, "sx"}});
    const auto& follower = *paths.at("R2")->schedule;
    CHECK(follower.visits.front().departure == 7s);
    CHECK(follower.visits.front().departure < paths.at("R1")->schedule->visits.back().arrival);
}

TEST_CASE("Separate encounters keep independent orders after a passing place", "[pbs][maneuver]") {
    const auto path = [](double side) {
        auto route = std::make_shared<RouteEstimate>();
        route->nodes = {"start", "X", "bay", "Y", "goal"};
        route->edges = {"enter-X", "leave-X", "enter-Y", "leave-Y"};
        auto& schedule = route->schedule.emplace();
        schedule.start_visit = 4;
        // Между пересечениями X и Y роботы находятся в разных карманах.
        for (const auto x : {-10 * side, 0., 0., 0., 10 * side, 20., 20., 20., 30 * side}) {
            const auto i = schedule.reservations.size();
            schedule.reservations.push_back({location(x, 0, 4 + (i + 1) / 2), TimeWindow{i * 1s, (i + 1) * 1s}});
        }
        return route;
    };
    const PassageOrder at_x{{"R1", 5, false, "X"}, {"R2", 5, false, "X"}};
    const PassageOrder at_y{{"R2", 7, false, "Y"}, {"R1", 7, false, "Y"}};
    coordination::Branch branch{{{"R1", path(1)}, {"R2", path(-1)}}, {at_x, at_y}};
    const auto gates = coordination::maneuver_clearances(branch);
    REQUIRE(gates.size() == 2);
    CHECK(gates[0] == PassageOrder{{"R1", 6, true, "leave-X"}, {"R2", 5, true, "enter-X"}});
    CHECK(gates[1] == PassageOrder{{"R2", 8, true, "leave-Y"}, {"R1", 7, true, "enter-Y"}});
    CHECK_FALSE(coordination::cyclic(branch.paths, gates));
    branch.orders[1].before.element_id = "detour";
    CHECK(coordination::maneuver_clearances(branch) == coordination::Orders{gates[0]});
}

} // namespace
} // namespace traffic_planning_core::test
