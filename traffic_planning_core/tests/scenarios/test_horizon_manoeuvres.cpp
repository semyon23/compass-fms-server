#include "../support/AdmissionFixture.hpp"
#include "../support/DeadlockFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A short target cannot split a checked escape into a pocket", "[admission][horizon][deadlock]") {
    auto map = exchange_map();
    map.nodes.push_back({"T", {0, .6}});
    map.nodes.push_back({"P", {0, 4}});
    map.edges.push_back({"at", "A", "T"});
    map.edges.push_back({"tp", "T", "P"});
    map.edges.push_back({"pt", "P", "T"});
    map.edges.push_back({"ta", "T", "A"});
    auto fleet = exchange(map);
    fleet.robot().max_speed_mps = .25;
    AdmissionOptions policy{.horizon = BaseHorizon{.5, .25, 200ms}};

    SECTION("the first stop would leave the tail in the other robot's path") {
        const auto result = select_base(fleet, policy);
        REQUIRE(result.plans.size() == 2);
        const auto& escape = result.plans.front();
        CHECK(escape.cycle == CycleAction::Yield);
        CHECK(escape.edges == std::vector<std::string>{"at", "tp"});
        CHECK(escape.base_end == 2);
        REQUIRE(escape.required.size() == 4);
        CHECK(uses(escape.required.back(), NodeUse{"P"}));
        CHECK(result.plans.back().required.empty());
    }
    SECTION("a hard command limit prevents the whole manoeuvre") {
        policy.max_new_edges = 1;
        const auto result = select_base(fleet, policy);
        REQUIRE(result.waiting.cycles.at(0).edges.size() == 2);
        CHECK(result.plans.at(0).base_end == 0);
        CHECK(result.plans.at(0).required.empty());
        CHECK(result.plans.at(1).required.empty());
    }
}

TEST_CASE("A cycle can advance past the target without replacing a promised operation", "[admission][horizon][deadlock]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"T", {0, .6}}, {"C", {0, 5}}, {"B", {6, 0}}},
                       .edges = {{"at", "A", "T"}, {"tc", "T", "C"}, {"cb", "C", "B"}, {"ba", "B", "A"}}});
    fleet.set_path("R1", "A", {"at", "tc", "cb"}, 0);
    fleet.set_path("R2", "B", {"ba"}, 0);
    fleet.robot().max_speed_mps = .25;
    fleet.execution().operations.push_back({"pickup", 2, 1s});
    REQUIRE(choice(fleet).base_end == 2);
    const auto result = select_base(fleet, {.horizon = BaseHorizon{.5, .25, 200ms}});
    const auto& move = result.plans.at(0);
    CHECK(move.cycle == CycleAction::Advance);
    CHECK(move.edges == fleet.execution().edges);
    CHECK(move.base_end == 2);
    CHECK(move.required.size() == 4);
    CHECK(result.plans.at(1).required.empty());
}

TEST_CASE("A short return clears the junction and keeps the exit protected", "[admission][horizon][deadlock]") {
    SippFixture fleet({.nodes = {{"H", {-5, 0}}, {"J", {0, 0}}, {"T", {0, 5}}, {"E", {5, 0}}, {"F", {10, 0}}},
                       .edges = {{"hj", "H", "J"}, {"jt", "J", "T"}, {"tj", "T", "J"},
                                 {"je", "J", "E"}, {"ef", "E", "F"}}});
    fleet.set_path("R1", "J", {"jt", "tj", "je", "ef"}, 1);
    fleet.set_path("R2", "H", {"hj"}, 0);
    fleet.at_node(1);
    const auto result = select_base(fleet, {.horizon = BaseHorizon{2., 1., 200ms}});
    REQUIRE(result.waiting.returns.size() == 1);
    const auto& exit = result.waiting.returns.front();
    CHECK(exit.area.overlaps(location(5).area));
    CHECK_FALSE(exit.area.overlaps(location(10).area));
    const auto& returning = result.plans.at(0);
    CHECK(returning.previous_end == 1);
    CHECK(returning.base_end == 3);
    CHECK(returning.edges == fleet.execution().edges);
    REQUIRE(returning.required.size() == 4);
    CHECK(uses(returning.required.back(), NodeUse{"E"}));
    CHECK(result.plans.at(1).required.empty());
}

TEST_CASE("PBS checks the leader's actual grant even when the follower has enough base", "[admission][horizon][pbs]") {
    SippFixture fleet({.nodes = {{"A", {-12, 0}}, {"X", {-8, 0}}, {"Y", {-4, 0}},
                                 {"B", {0, 0}}, {"C", {.6, 0}}, {"D", {4, 0}}},
                       .edges = {{"ax", "A", "X"}, {"xy", "X", "Y"}, {"yb", "Y", "B"},
                                 {"bc", "B", "C"}, {"cd", "C", "D"}}});
    fleet.set_path("R1", "B", {"bc", "cd"}, 0);
    fleet.set_path("R2", "A", {"ax", "xy", "yb"}, 1);
    for (auto& robot : fleet.snapshot.robots) robot.max_speed_mps = .25;
    request_move(fleet, "R1", "D");
    request_move(fleet, "R2", "B");

    for (const auto target : {.5, 2.}) {
        CAPTURE(target);
        const auto result = select_base(fleet, {.horizon = BaseHorizon{target, target / 2, 200ms}});
        REQUIRE(result.proposals.size() == 1);
        const auto& routes = result.proposals.front().routes;
        REQUIRE(routes.contains("R1"));
        CHECK(routes.at("R1").route.edges == std::vector<std::string>{"bc", "cd"});
        const auto& leader = result.plans.at(0);
        const auto& follower = result.plans.at(1);
        // В C корпус R1 ещё перекрывает B. Только выдача до D позволяет принять зависимый маршрут.
        const bool clears_start = target > .6;
        CHECK(leader.base_end == (clears_start ? 2 : 1));
        CHECK(routes.contains("R2") == clears_start);
        CHECK(follower.previous_end == 1);
        CHECK(follower.base_end == 1);
        CHECK(follower.required.empty());
        if (clears_start) CHECK(follower.decision == Decision::Keep);
    }
}

} // namespace
} // namespace traffic_planning_core::test
