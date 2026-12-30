#include "../support/DeadlockFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <limits>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

SippFixture dead_end() {
    SippFixture fleet({.nodes = {{"H", {-5, 0}}, {"J", {0, 0}}, {"T", {0, 5}}, {"E", {5, 0}}},
                       .edges = {{"hj", "H", "J"}, {"jt", "J", "T"}, {"tj", "T", "J"}, {"je", "J", "E"}}});
    fleet.set_path("R1", "J", {"jt", "tj", "je"}, 1);
    fleet.set_path("R2", "H", {"hj"}, 0);
    fleet.at_node(1);
    return fleet;
}

TEST_CASE("A known return protects the mouth of a dead end before a delayed operation finishes", "[deadlock]") {
    auto fleet = dead_end();
    fleet.execution().operations.push_back({"unload", 1, {}, 0ms});
    fleet.sample().status = MotionStatus::Operating;
    const auto plan = fleet.plan().value();
    REQUIRE(plan.waiting.returns.size() == 1);
    CHECK(plan.waiting.returns[0].robot_id == "R1");
    CHECK(plan.waiting.returns[0].visit == 2);
    CHECK(plan.waiting.returns[0].area.overlaps(location(0).area));
    CHECK(plan.waiting.returns[0].area.overlaps(location(5).area));
    CHECK(plan.flow.limits.at("R2").through == 0);
    CHECK(plan.flow.limits.at("R2").reason == FlowReason::RequiredExit);
    REQUIRE(plan.waiting.dependencies.size() == 1);
    CHECK(plan.waiting.dependencies[0].reason == WaitReason::RequiredExit);
    CHECK(plan.waiting.dependencies[0].owner == "R1");
    CHECK(plan.waiting.cycles.empty());
    CHECK(fleet.snapshot.required_exits.empty());
}

TEST_CASE("The only holder can reverse out of a dead end after a confirmed stop", "[deadlock]") {
    const auto fleet = dead_end();
    const auto plan = fleet.plan().value();
    CHECK(plan.flow.limits.at("R1").through == 3);
    CHECK(plan.flow.limits.at("R2").through == 0);
    CHECK(plan.reservations.robots.at("R1").route->base_end == 1);
}

TEST_CASE("A confirmed outbound base does not conflict with its own inbound tail", "[deadlock]") {
    auto fleet = dead_end();
    fleet.execution().base_end = 2;
    const auto plan = fleet.plan().value();
    CHECK(plan.flow.limits.at("R1").through == 3);
    CHECK(plan.flow.limits.at("R2").through == 0);
}

TEST_CASE("An unconfirmed arrival cannot reverse a corridor under an inbound base", "[deadlock]") {
    auto fleet = dead_end();
    fleet.at_node(0);
    fleet.on_edge(0, {0, 3.}, 0.4);
    CHECK(fleet.plan().value().flow.limits.at("R1").through == 1);
}

TEST_CASE("The planner does not invent a return after an unspecified future mission", "[deadlock]") {
    auto fleet = dead_end();
    fleet.execution().edges.resize(1);
    fleet.snapshot.executions[1].edges.push_back("je");
    const auto plan = fleet.plan().value();
    CHECK(plan.waiting.returns.empty());
    CHECK(plan.flow.limits.at("R2").through == 2);
}

TEST_CASE("A known return survives a missing observation and cannot be consumed by a duplicate", "[deadlock]") {
    auto fleet = dead_end();
    fleet.accept();
    fleet.execution().observation.reset();
    const auto plan = fleet.plan().value();
    CHECK(plan.waiting.returns.size() == 1);
    CHECK(plan.flow.limits.at("R2").through == 0);
    fleet.accept();
    CHECK(fleet.plan().value().waiting.returns.size() == 1);
}

TEST_CASE("Removing a forecast during the same step cannot erase the protected return", "[deadlock]") {
    auto fleet = dead_end();
    fleet.accept();
    fleet.execution().edges.resize(1);
    const auto plan = fleet.plan().value();
    REQUIRE(plan.waiting.returns.size() == 1);
    CHECK(plan.flow.limits.at("R2").through == 0);
    CHECK(plan.waiting.returns == fleet.state.returns);
}

TEST_CASE("A malformed stored return is rejected before resolving affected stops", "[deadlock]") {
    auto fleet = dead_end();
    fleet.accept();
    REQUIRE(fleet.state.returns.size() == 1);
    auto& saved = fleet.state.returns.front();
    SECTION("non-finite gap") { saved.minimum_gap_m = std::numeric_limits<double>::quiet_NaN(); }
    SECTION("negative gap") { saved.minimum_gap_m = -1.; }
    SECTION("missing area") { saved.area = {}; }
    const auto result = fleet.plan();
    REQUIRE_FALSE(result);
    CHECK(result.error() == PlanningError::InvalidReservation);
}

TEST_CASE("A chain of protected returns reaches the last affected stop regardless of input order", "[deadlock]") {
    SippFixture fleet({.nodes = {{"X", {0, 2}}, {"Y", {12, 2}}, {"A", {0, 0}}, {"T", {5, 0}},
                                 {"C", {-5, 0}}, {"P", {-5, -2}}, {"Z", {-5, -8}}, {"Q", {-10, -2}}},
                       .edges = {{"xy", "X", "Y"}, {"yx", "Y", "X"}, {"at", "A", "T"}, {"ta", "T", "A"},
                                 {"ac", "A", "C"}, {"pz", "P", "Z"}, {"zp", "Z", "P"}, {"pq", "P", "Q"}}});
    fleet.snapshot.minimum_robot_gap_m = 2.;
    fleet.set_path("R1", "X", {"xy", "yx"}, 1);
    fleet.set_path("R2", "A", {"at", "ta", "ac"}, 1);
    fleet.set_path("R3", "P", {"pz", "zp", "pq"}, 1);
    // X исключает остановку в A. Продление защиты до C исключает остановку в P.
    const auto plan = fleet.plan().value();
    REQUIRE(plan.waiting.returns.size() == 3);
    const auto& last = plan.waiting.returns.back();
    REQUIRE(last.robot_id == "R3");
    CHECK(last.area.overlaps(location(-10, -2).area));

    std::ranges::reverse(fleet.snapshot.executions);
    CHECK(fleet.plan().value().waiting.returns == plan.waiting.returns);
}

TEST_CASE("Discarding an inferred return does not install it in planning state", "[deadlock]") {
    auto fleet = dead_end();
    const auto plan = fleet.plan().value();
    const auto state = fleet.planner.apply_feedback(fleet.state, plan, {plan.source, ApplicationStatus::Discarded});
    REQUIRE(state);
    CHECK(state->returns.empty());
}

TEST_CASE("Omission of a robot from a snapshot cannot cancel its confirmed return", "[deadlock]") {
    auto fleet = dead_end();
    fleet.accept();
    fleet.snapshot.executions.erase(fleet.snapshot.executions.begin());
    fleet.snapshot.robots.erase(fleet.snapshot.robots.begin());
    const auto plan = fleet.plan().value();
    CHECK(plan.waiting.returns.size() == 1);
    CHECK(plan.flow.limits.at("R2").through == 0);
}

TEST_CASE("A confirmed exit replaces the return constraint with actual protection", "[deadlock]") {
    auto fleet = dead_end();
    fleet.accept();
    fleet.execution().base_end = 2;
    fleet.advance(100ms);
    fleet.on_edge(1, {0, 3.}, 0.3);
    const auto result = fleet.plan().value();
    CHECK(result.waiting.returns.empty());
    CHECK(result.flow.limits.at("R2").through == 0);
    CHECK(result.reservations.robots.at("R1").route->base_end == 2);
}

TEST_CASE("A detached timed route evaluation sees the same return as the group", "[deadlock]") {
    auto fleet = dead_end();
    const auto route = fleet.planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state},
                                                     {"approach", "R2", "J", RoutingWindow{60s}});
    CHECK_FALSE(route);
    request_move(fleet, "R2", "J");
    const auto result = coordinate(fleet).value();
    CHECK(result.proposals.at(0).routes.empty());
    CHECK(result.flow.limits.at("R2").through == 0);
}

TEST_CASE("An explicit required exit also protects a stop without any inferred return", "[deadlock]") {
    auto fleet = dead_end();
    fleet.execution().edges.resize(1);
    fleet.snapshot.required_exits.push_back({"R1", 8, location(0).area});
    const auto plan = fleet.plan().value();
    CHECK(plan.waiting.returns.empty());
    CHECK(plan.flow.limits.at("R2").through == 0);
    REQUIRE(plan.waiting.dependencies.size() == 1);
    CHECK(plan.waiting.dependencies[0].owner_visit == 8);
}

TEST_CASE("A protected return honours manual restrictions at the first possible stop", "[deadlock]") {
    SippFixture fleet({.nodes = {{"J", {0, 0}}, {"T", {0, 5}}, {"E", {5, 0}}},
                       .edges = {{"jt", "J", "T"}, {"tj", "T", "J"}, {"je", "J", "E"}}});
    fleet.set_path("R1", "J", {"jt", "tj", "je"}, 1);
    fleet.at_node(1);
    const auto zone = rectangle(-.5, -.5, .5, .5);
    const auto protects_exit = [&] {
        return fleet.plan().value().waiting.returns.at(0).area.overlaps(location(5).area);
    };
    CHECK_FALSE(protects_exit());
    SECTION("no stopping") { fleet.context().no_stop_areas.push_back(zone); }
    SECTION("exclusive crossing") { fleet.snapshot.conflict_zones.emplace("mouth", zone); }
    CHECK(protects_exit());
}

TEST_CASE("A return through a transit point protects the first holding node beyond it", "[deadlock]") {
    SippFixture fleet({.nodes = {{"H", {-4, 0}}, {"J", {0, 0}}, transit("M", {0, 2}), {"T", {0, 5}}},
                       .edges = {{"hj", "H", "J"}, {"jm", "J", "M"}, {"mt", "M", "T"},
                                 {"tm", "T", "M"}, {"mj", "M", "J"}}});
    fleet.set_path("R1", "J", {"jm", "mt", "tm", "mj"}, 2);
    fleet.set_path("R2", "H", {"hj"}, 0);
    fleet.at_node(2);
    const auto result = fleet.plan().value();
    REQUIRE(result.waiting.returns.size() == 1);
    CHECK(result.waiting.returns[0].area.overlaps(location(0).area));
    CHECK(result.flow.limits.at("R2").through == 0);
}

} // namespace
} // namespace traffic_planning_core::test
