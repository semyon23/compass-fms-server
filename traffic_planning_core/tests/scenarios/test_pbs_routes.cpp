#include "../support/PbsFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture bypass(bool third = false) {
    NetworkDefinition map{.nodes = {{"A", {0, 0}}, {"D", {6, 0}}, {"C", {0, 4}},
                                    {"U", {3, -9}}, {"V", {3, 1}}, {"L", {3, 2}}, {"T", {3, 6}}},
                          .edges = {{"ad", "A", "D"}, {"ac", "A", "C"}, {"cd", "C", "D", {{6, 4}}},
                                    {"uv", "U", "V"}, {"lt", "L", "T"}}};
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ad"}, 0);
    fleet.set_path("R2", "U", {"uv"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    request_move(fleet, "R1", "D");
    request_move(fleet, "R2", "V", 10s);
    if (third) {
        fleet.set_path("R3", "L", {"lt"}, 0);
        fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
        fleet.snapshot.robots.back().max_speed_mps = 0.8;
        request_move(fleet, "R3", "T");
    }
    return fleet;
}

TEST_CASE("PBS can select the second branch to avoid delaying the faster robot", "[pbs]") {
    auto fleet = pbs_crossing();
    fleet.robot().max_speed_mps = 0.5;
    const auto first = proposal(fleet, 2);
    CHECK(first.limited);
    CHECK(first.cost.total_loss == 12s);
    const auto best = proposal(fleet);
    REQUIRE_FALSE(best.failure);
    CHECK_FALSE(best.limited);
    CHECK(best.order.at(0).before.robot_id == "R2");
    CHECK(best.cost.total_loss == 6s);
    CHECK(best.cost.changed_routes == 0);
    CHECK(best.routes.at("R1").free_travel == 12s);
    CHECK(disjoint(best));
}

TEST_CASE("A detour removes its old precedence and counts extra travel exactly once", "[pbs]") {
    const auto group = proposal(bypass());
    REQUIRE_FALSE(group.failure);
    CHECK(group.order.empty());
    CHECK(group.routes.at("R1").route.edges == std::vector<std::string>{"ac", "cd"});
    CHECK(group.cost.total_loss == 8s);
    CHECK(group.cost.waiting == 0ms);
    CHECK(group.cost.changed_routes == 1);
    CHECK(group.cost.extra_distance_m == 8.);
    CHECK(disjoint(group));
}

TEST_CASE("A gain exactly equal to the switching margin keeps the previous route with refreshed timing", "[pbs]") {
    const auto fleet = bypass();
    const auto keep = proposal(fleet, 128, 2s);
    REQUIRE_FALSE(keep.failure);
    CHECK(keep.routes.at("R1").route.edges == std::vector<std::string>{"ad"});
    CHECK(keep.cost.total_loss == 10s);
    CHECK(keep.cost.waiting == 10s);
    CHECK(keep.cost.changed_routes == 0);
    CHECK(keep.order.at(0).before.robot_id == "R2");
    CHECK(disjoint(keep));
    const auto change = proposal(fleet, 128, 1999ms);
    CHECK(change.cost.total_loss == 8s);
    CHECK(change.cost.changed_routes == 1);
}

TEST_CASE("PBS merges another group touched by a bypass and compares waiting again", "[pbs][merge]") {
    auto fleet = bypass(true);
    fleet.snapshot.movements.clear();
    CHECK(fleet.plan()->conflicts.groups == Groups{{"R1", "R2"}, {"R3"}});
    request_move(fleet, "R1", "D");
    request_move(fleet, "R2", "V", 10s);
    request_move(fleet, "R3", "T");
    const auto result = coordinate(fleet, 128, 0ms).value();
    REQUIRE(result.proposals.size() == 1);
    const auto& group = result.proposals.front();
    REQUIRE_FALSE(group.failure);
    CHECK(group.members == std::vector<std::string>{"R1", "R2", "R3"});
    CHECK_FALSE(group.limited);
    CHECK(group.cost.total_loss == 9s);
    CHECK(group.cost.waiting == 1s);
    CHECK(group.routes.at("R1").route.edges == std::vector<std::string>{"ac", "cd"});
    REQUIRE(group.order.size() == 1);
    CHECK(group.order.front().before.robot_id == "R3");
    CHECK(group.order.front().after.element_id == "cd");
    CHECK(disjoint(group));
    const auto stable = proposal(fleet);
    CHECK(stable.cost.total_loss == 10s);
    CHECK(stable.cost.changed_routes == 0);
    CHECK(disjoint(stable));
}

TEST_CASE("A merge cannot reset the search budget or leak a previously isolated route", "[pbs][merge]") {
    const auto result = coordinate(bypass(true), 4).value();
    REQUIRE(result.proposals.size() == 1);
    const auto& group = result.proposals.front();
    CHECK(group.members.size() == 3);
    CHECK(group.branches == 4);
    CHECK(group.limited);
    CHECK(group.failure == PlanningError::SearchLimitReached);
    CHECK(group.routes.empty());
}

TEST_CASE("A new job can prefer waiting when a fast bypass delays a previously solved neighbour", "[pbs][merge]") {
    auto fleet = bypass(true);
    auto& neighbour = fleet.snapshot.executions.back();
    neighbour.id.robot_id = "R0";
    neighbour.observation->execution = neighbour.id;
    fleet.snapshot.robots.back().robot_id = "R0";
    fleet.snapshot.robots.back().max_speed_mps = 0.5;
    fleet.snapshot.executions.erase(fleet.snapshot.executions.begin());
    fleet.robot().stationary = StationaryObservation{1, 0ms, 1s, {0, 0}};
    fleet.snapshot.movements.clear();
    request_move(fleet, "R1", "D");
    request_move(fleet, "R2", "V", 10s);
    request_move(fleet, "R0", "T");
    const auto result = coordinate(fleet, 128, 0ms).value();
    REQUIRE(result.proposals.size() == 1);
    const auto& group = result.proposals.front();
    REQUIRE_FALSE(group.failure);
    CHECK_FALSE(group.limited);
    CHECK(group.members == std::vector<std::string>{"R0", "R1", "R2"});
    CHECK(group.routes.at("R1").route.edges == std::vector<std::string>{"ad"});
    CHECK(group.cost.waiting == 10s);
    CHECK(group.cost.total_loss == 10s);
    CHECK(group.routes.at("R0").loss == 0s);
    CHECK(disjoint(group));
}

TEST_CASE("PBS cannot use a mandatory exit as the group's final waiting place", "[pbs]") {
    auto map = straight();
    map.nodes.push_back({"P", {3, 5}});
    SippFixture fleet(map);
    fleet.add_idle("R2", "P", {3, 5});
    fleet.snapshot.required_exits = {{"R2", 7, location(4).area}};
    request_move(fleet, "R1", "B");
    const auto group = proposal(fleet);
    CHECK(group.members == std::vector<std::string>{"R1", "R2"});
    CHECK(group.failure == PlanningError::RouteBlocked);
    CHECK(group.routes.empty());
    fleet.snapshot.required_exits.clear();
    CHECK_FALSE(proposal(fleet).failure);
}

TEST_CASE("An unrequested robot keeps its forecast and does not receive a trial route", "[pbs]") {
    auto fleet = cross_traffic();
    request_move(fleet, "R1", "E");
    const auto group = proposal(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.members == std::vector<std::string>{"R1", "R2"});
    CHECK(group.routes.size() == 1);
    CHECK(group.routes.at("R1").loss == 6s);
    CHECK(group.order.empty());
}

TEST_CASE("A fixed base takes precedence even when delaying the leader would be cheaper", "[pbs]") {
    auto fleet = pbs_crossing();
    fleet.robot().max_speed_mps = 0.5;
    fleet.execution().base_end = 1;
    const auto group = proposal(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.order.empty());
    CHECK(group.routes.at("R1").route.schedule->start_visit == 1);
    CHECK(group.routes.at("R2").loss == 12s);
    CHECK(group.routes.at("R2").route.schedule->dependencies.at(0).owner == "R1");
    CHECK(disjoint(group));
}

TEST_CASE("A costly prior suffix is retained only if it can still reach the requested goal", "[pbs]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ac", "cd"}, 0);
    request_move(fleet, "R1", "D");
    const auto limited = proposal(fleet, 1, 4s);
    CHECK(limited.limited);
    CHECK(limited.cost.total_loss == 4s);
    CHECK(limited.cost.changed_routes == 0);
    const auto keep = proposal(fleet, 128, 4s);
    CHECK(keep.cost.total_loss == 4s);
    CHECK(keep.cost.changed_routes == 0);
    const auto change = proposal(fleet, 128, 3999ms);
    CHECK(change.cost.total_loss == 0s);
    CHECK(change.cost.changed_routes == 1);
    SECTION("the first edge is closed") { fleet.context().first_blocked_edge = 0; }
    SECTION("the old route misses the deadline") { fleet.snapshot.movements[0].timing->latest_arrival = 7s; }
    SECTION("Control changed the destination") { fleet.snapshot.movements[0].goal_id = "B"; }
    const auto safe = proposal(fleet, 128, 1h);
    REQUIRE_FALSE(safe.failure);
    CHECK(safe.routes.at("R1").route.edges.front() == "ab");
    CHECK(safe.cost.changed_routes == 1);
    CHECK(safe.cost.total_loss == 0s);
}

TEST_CASE("An indefinite stop at a common goal cannot be resolved by a fictitious release", "[pbs]") {
    SippFixture fleet({.nodes = {{"A", {-3, 0}}, {"B", {3, 0}}, {"C", {0, 0}}},
                       .edges = {{"ac", "A", "C"}, {"bc", "B", "C"}}});
    fleet.set_path("R1", "A", {"ac"}, 0);
    fleet.set_path("R2", "B", {"bc"}, 0);
    request_move(fleet, "R1", "C");
    request_move(fleet, "R2", "C");
    const auto group = proposal(fleet);
    CHECK(group.failure == PlanningError::NoCompatibleSchedule);
    CHECK_FALSE(group.limited);
    CHECK(group.routes.empty());
}

TEST_CASE("A mandatory operation after base is never discarded for a cheaper group plan", "[pbs]") {
    auto fleet = pbs_crossing();
    fleet.execution().operations.push_back({"unload", 1, 2s});
    const auto group = proposal(fleet);
    CHECK(group.failure == PlanningError::UnreconciledExecution);
    CHECK(group.routes.empty());
}

TEST_CASE("Earliest arrival in PBS keeps the map penalty separate from elapsed seconds", "[pbs]") {
    auto map = detour();
    map.edges.front().cost = 30.;
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    CHECK(fleet.probe()->travel_time == 10s);
    request_move(fleet, "R1", "D");
    const auto group = proposal(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.routes.at("R1").free_travel == 6s);
    CHECK(group.cost.total_loss == 0ms);
    CHECK(group.cost.penalty_seconds == 30.);
}

} // namespace
} // namespace traffic_planning_core::test
