#include "../support/DeadlockFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture triangle(std::size_t base) {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {6, 0}}, {"C", {0, 5}}},
                       .edges = {{"ac", "A", "C"}, {"cb", "C", "B"}, {"ba", "B", "A"}}});
    fleet.set_path("R1", "A", {"ac", "cb"}, base);
    fleet.set_path("R2", "B", {"ba"}, 0);
    return fleet;
}

TEST_CASE("Circular projections span the seam in both travel directions", "[deadlock][flow]") {
    for (const bool reverse : {false, true}) {
        SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {6, 0}}, {"C", {6, 6}}, {"D", {0, 6}}},
                           .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"}, {"da", "D", "A"},
                                     {"ad", "A", "D"}, {"dc", "D", "C"}, {"cb", "C", "B"}, {"ba", "B", "A"}},
                           .sections = {{"loop", {"ab", "bc", "cd", "da"}}}});
        fleet.set_path("R1", "A", {reverse ? "ad" : "ab"}, 1);
        fleet.set_path("R2", "C", {reverse ? "cb" : "cd"}, 1);
        const auto check_seam = [&](double expected_gap) {
            const auto plan = fleet.plan().value();
            const auto& gaps = plan.flow.sections[0].gaps;
            REQUIRE(gaps.size() == 2);
            CHECK(gaps[0].leader == gaps[1].follower);
            CHECK(gaps[1].leader == gaps[0].follower);
            for (const auto& pair : gaps) CHECK(std::abs(pair.available_m - expected_gap) < 1e-8);
            CHECK(plan.flow.limits.at("R1").through == 1);
            CHECK(plan.flow.limits.at("R2").through == 1);
        };
        check_seam(11.3 - 2 * fleet.execution().position_tolerance_m);
        fleet.report_origin_positions();
        check_seam(11.3);
    }
}

TEST_CASE("A cycle with a safe issued departure waits for independent physical progress", "[deadlock]") {
    auto fleet = triangle(1);
    const auto plan = fleet.plan().value();
    REQUIRE(plan.waiting.cycles.size() == 1);
    const auto& cycle = plan.waiting.cycles[0];
    CHECK(cycle.action == CycleAction::ContinueBase);
    CHECK(cycle.robot_id == "R1");
    CHECK(cycle.attempts == 0);
    CHECK(cycle.edges.empty());
    CHECK(plan.flow.limits.at("R2").through == 0);
    fleet.accept();
    fleet.advance(100ms);
    fleet.at_node(1);
    const auto updated = fleet.plan().value();
    CHECK(updated.waiting.cycles.empty());
    CHECK(updated.flow.limits.at("R2").through == 1);
}

TEST_CASE("A base ending in a conflict zone is not a verified escape", "[deadlock]") {
    auto fleet = triangle(1);
    fleet.snapshot.conflict_zones["gate"] = rectangle(-1, 4, 1, 6);
    const auto plan = coordinate(fleet).value();
    REQUIRE_FALSE(plan.flow.limits.at("R1").through);
    CHECK(plan.waiting.cycles.at(0).action == CycleAction::NeedsControl);
    CHECK_FALSE(plan.waiting.cycles.at(0).robot_id);
    CHECK(plan.reservations.robots.at("R1").route->base_end == 1);
}

TEST_CASE("A safe approach that frees the required space breaks a wait cycle without a detour", "[deadlock]") {
    const auto fleet = triangle(0);
    const auto plan = fleet.plan().value();
    REQUIRE(plan.waiting.cycles.size() == 1);
    const auto& cycle = plan.waiting.cycles[0];
    CHECK(cycle.action == CycleAction::Advance);
    CHECK(cycle.robot_id == "R1");
    CHECK(cycle.edges == std::vector<std::string>{"ac"});
    CHECK(cycle.attempts == 0);
    CHECK(plan.flow.limits.at("R1").through == 1);
    CHECK(plan.flow.limits.at("R2").through == 0);
}

TEST_CASE("An unhelpful approach is withheld when the body still blocks the only exit", "[deadlock]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {6, 0}}, {"C", {0, 0.4}}},
                       .edges = {{"ac", "A", "C"}, {"cb", "C", "B"}, {"ba", "B", "A"}}});
    fleet.set_path("R1", "A", {"ac", "cb"}, 0);
    fleet.set_path("R2", "B", {"ba"}, 0);
    const auto plan = coordinate(fleet).value();
    CHECK(plan.waiting.cycles.at(0).action == CycleAction::NeedsControl);
    CHECK(plan.flow.limits.at("R1").through == 0);
    CHECK(plan.flow.limits.at("R1").reason == FlowReason::WaitCycle);
    CHECK(plan.flow.sections[0].entries.empty());
}

TEST_CASE("The selected PBS detour is checked before searching for another holding point", "[deadlock]") {
    auto map = detour();
    map.edges.push_back({"ba", "B", "A"});
    auto fleet = exchange(map);
    fleet.execution().edges.push_back("bd");
    fleet.snapshot.movements.front().goal_id = "D";
    const auto plan = coordinate(fleet).value();
    REQUIRE(plan.waiting.cycles.size() == 1);
    const auto& cycle = plan.waiting.cycles[0];
    CHECK(cycle.action == CycleAction::Detour);
    CHECK(cycle.robot_id == "R1");
    CHECK(cycle.edges == std::vector<std::string>{"ac", "cd"});
    CHECK(plan.flow.limits.at("R1").through == 0);
}

TEST_CASE("An ordinary PBS precedence at a crossing is not an occupied-position cycle", "[deadlock]") {
    const auto plan = coordinate(pbs_crossing()).value();
    REQUIRE_FALSE(plan.proposals.at(0).order.empty());
    CHECK(plan.waiting.dependencies.empty());
    CHECK(plan.waiting.cycles.empty());
    CHECK(plan.waiting.clearances.empty());
}

TEST_CASE("A stationary terminal blocker is referred to Control only after a failed bypass", "[deadlock]") {
    SippFixture fleet(straight());
    fleet.add_idle("R2", "B", {4, 0});
    request_move(fleet, "R1", "B");
    const auto plan = coordinate(fleet).value();
    CHECK(plan.waiting.cycles.empty());
    REQUIRE(plan.waiting.clearances.size() == 1);
    const auto& request = plan.waiting.clearances[0];
    CHECK(request.blocker == "R2");
    CHECK(request.status == ClearanceStatus::NeedsGoal);
    CHECK(request.waiting == PassageKey{"move-R1", {"R1", 1, true, "ab"}});
    CHECK(plan.reservations.blocker("R1", request.required)->owner == "R2");
    CHECK(plan.plans.empty());
    CHECK(fleet.snapshot.movements.size() == 1);
}

TEST_CASE("An available detour avoids asking Control to relocate the stationary robot", "[deadlock]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.add_idle("R2", "B", {3, 0});
    request_move(fleet, "R1", "D");
    const auto plan = coordinate(fleet).value();
    REQUIRE_FALSE(plan.proposals[0].failure);
    CHECK(plan.waiting.clearances.empty());
    CHECK(plan.waiting.cycles.empty());
}

TEST_CASE("A chain reaching an idle robot has one terminal request and no cycle", "[deadlock]") {
    SippFixture fleet(timed_path());
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.set_path("R2", "B", {"bc"}, 0);
    fleet.add_idle("R3", "C", {8, 0});
    request_move(fleet, "R1", "B");
    request_move(fleet, "R2", "C");
    const auto plan = coordinate(fleet).value();
    CHECK(plan.waiting.dependencies.size() == 2);
    CHECK(plan.waiting.cycles.empty());
    REQUIRE(plan.waiting.clearances.size() == 1);
    CHECK(plan.waiting.clearances.front().blocker == "R3");
    CHECK(plan.waiting.clearances.front().waiting.request_id == "move-R2");
}

TEST_CASE("Losing localization cannot turn an old observation into a request to move", "[deadlock]") {
    SippFixture fleet(straight());
    fleet.add_idle("R2", "B", {4, 0});
    request_move(fleet, "R1", "B");
    const auto plan = coordinate(fleet).value();
    fleet.state = fleet.planner.apply_feedback(fleet.state, plan, {plan.source, ApplicationStatus::Applied}).value();
    ++fleet.snapshot.id.sequence;
    fleet.advance(1s);
    const auto unknown = coordinate(fleet).value();
    CHECK(unknown.waiting.clearances.empty());
    CHECK_FALSE(unknown.reservations.robots.at("R2").occupancy->confirmed);
    CHECK(unknown.flow.limits.at("R1").through == 0);
}

TEST_CASE("Every real owner of the first blocked passage appears even when another ID sorts first", "[deadlock]") {
    auto fleet = exchange();
    fleet.add_idle("A0", "B", {3, 0});
    const auto plan = coordinate(fleet).value();
    const auto& edges = plan.waiting.dependencies;
    CHECK(std::ranges::count_if(edges, [](const auto& edge) {
        return edge.waiting.robot_id == "R1";
    }) == 2);
    REQUIRE(plan.waiting.cycles.size() == 1);
    CHECK(plan.waiting.cycles[0].members == std::vector<std::string>{"R1", "R2"});
}

TEST_CASE("The first occupied step masks later obstructions until actual clearance", "[deadlock]") {
    SippFixture fleet(timed_path());
    fleet.add_idle("R2", "B", {5, 0});
    fleet.add_idle("R3", "C", {8, 0});
    const auto plan = fleet.plan().value();
    REQUIRE(plan.waiting.dependencies.size() == 1);
    CHECK(plan.waiting.dependencies[0].owner == "R2");
    CHECK(plan.waiting.dependencies[0].waiting.visit == 1);
    CHECK(plan.waiting.clearances.empty());
}

TEST_CASE("An unrelated robot can extend during an unresolved exchange", "[deadlock]") {
    auto map = exchange_map();
    map.nodes.push_back({"C", {20, 0}});
    map.nodes.push_back({"D", {25, 0}});
    map.edges.push_back({"cd", "C", "D"});
    auto fleet = exchange(map);
    fleet.set_path("R3", "C", {"cd"}, 0);
    request_move(fleet, "R3", "D");
    const auto plan = coordinate(fleet).value();
    CHECK(plan.waiting.cycles.at(0).action == CycleAction::NeedsControl);
    CHECK(plan.flow.limits.at("R3").through == 1);
    CHECK(plan.reservations.robots.at("R3").route->base_end == 0);
}

TEST_CASE("A blocked chain with unknown surroundings requests verification before yielding", "[deadlock]") {
    auto fleet = exchange(with_pocket());
    fleet.execution().surroundings.reset();
    const auto plan = coordinate(fleet).value();
    REQUIRE(plan.waiting.cycles.size() == 1);
    CHECK(plan.waiting.cycles[0].action == CycleAction::InsufficientData);
    CHECK(plan.waiting.cycles[0].edges.empty());
}

TEST_CASE("Two simultaneous cycles cannot select the same physical pocket", "[deadlock]") {
    auto map = with_pocket();
    map.nodes.push_back({"C", {0, 6}});
    map.nodes.push_back({"D", {4, 6}});
    map.edges.push_back({"cd", "C", "D"});
    map.edges.push_back({"dc", "D", "C"});
    map.edges.push_back({"cp", "C", "P"});
    map.edges.push_back({"pc", "P", "C"});
    auto fleet = exchange(map);
    fleet.set_path("R3", "C", {"cd"}, 0);
    fleet.set_path("R4", "D", {"dc"}, 0);
    request_move(fleet, "R3", "D");
    request_move(fleet, "R4", "C");
    const auto result = coordinate(fleet).value();
    REQUIRE(result.waiting.cycles.size() == 2);
    CHECK(std::ranges::count(result.waiting.cycles, CycleAction::Yield, &WaitCycle::action) == 1);
    CHECK(result.plans.empty());
}

} // namespace
} // namespace traffic_planning_core::test
