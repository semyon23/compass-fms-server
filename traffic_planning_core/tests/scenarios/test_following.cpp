#include "../support/FlowFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("Two robots can move on distinct lanes of one physical section", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    const auto result = fleet.plan().value();
    const auto& main = result.flow.sections.at(0);
    CHECK(main.phase == FlowPhase::Forward);
    CHECK(main.holders.size() == 2);
    CHECK(main.entries.empty());
    CHECK(result.flow.limits.at("R1").through == 8);
    CHECK(result.flow.limits.at("R2").through == 1);
    CHECK(result.flow.limits.at("R2").blocker == "R1");
    CHECK(result.plans.empty());
    CHECK(result.reservations.robots.at("R1").route->base_end == 1);
}

TEST_CASE("Each predecessor clears its own tail before the next extension", "[flow]") {
    FlowFixture fleet;
    fleet.chain(3);
    fleet.accept();
    fleet.tick(4100ms);
    fleet.moving(0, 13., 1.);
    const auto first = fleet.flow();
    CHECK(first.limits.at("R2").through == 2);
    CHECK(first.limits.at("R3").through == 1);
    CHECK(first.limits.at("R3").blocker == "R2");
    fleet.accept();
    fleet.tick(4200ms);
    fleet.moving(1, 7., 0.6);
    CHECK(fleet.limit("R3").through == 2);
}

TEST_CASE("Five robots at different speeds retain independently reachable stops", "[flow]") {
    FlowFixture fleet;
    fleet.chain(5);
    for (int i = 0; i < 5; ++i) fleet.moving(i, 25. - 6 * i, 1. - i * 0.15);
    const auto result = fleet.plan().value();
    REQUIRE(result.flow.sections.front().gaps.size() == 4);
    for (const auto& pair : result.flow.sections.front().gaps) {
        REQUIRE(pair.required_m);
        CHECK(pair.available_m > *pair.required_m);
    }
    for (const auto& [id, limit] : result.flow.limits) {
        CAPTURE(id);
        CHECK(limit.through == 2);
        CHECK(limit.base_end == 1);
    }
    std::vector<SpaceRequest> extensions;
    for (const auto& [id, records] : result.reservations.robots) {
        for (const auto& plan : records.planned) {
            if (plan.space.visit == 2) extensions.push_back({id, plan.space});
        }
    }
    CHECK(extensions.size() == 10);
    CHECK_FALSE(result.reservations.check_batch(extensions));
}

TEST_CASE("Every subset of five independent extensions preserves the original stops", "[flow]") {
    FlowFixture fleet;
    fleet.chain(5);
    for (int i = 0; i < 5; ++i) fleet.moving(i, 25. - 6 * i, 0.6);
    const auto candidate = fleet.flow();
    fleet.accept();
    for (int mask = 0; mask < 32; ++mask) {
        CAPTURE(mask);
        auto partial = fleet;
        partial.tick(4100ms);
        for (int i = 0; i < 5; ++i) {
            auto& path = partial.snapshot.executions[i];
            if (mask & (1 << i)) path.base_end = candidate.limits.at(path.id.robot_id).through.value();
        }
        const auto result = partial.plan().value();
        for (const auto& report : result.motion) {
            CHECK_FALSE(report.base_needs_review);
            CHECK(result.flow.limits.at(report.execution.robot_id).through.has_value());
        }
    }
}

TEST_CASE("A sudden stop between nodes grants no credit for future motion", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    for (const auto x : {6.1, 6.5, 6.75, 6.9, 7.4, 8.9}) {
        CAPTURE(x);
        fleet.moving(0, x, 0.);
        fleet.sample().status = MotionStatus::Interrupted;
        const auto halted = fleet.limit("R2");
        fleet.moving(0, x, 1.);
        CHECK(fleet.limit("R2") == halted);
        CHECK(halted.through == (x < 6.8 ? 1 : 2));
    }
}

TEST_CASE("A pallet can keep the previous node protected after the chassis clears it", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.moving(0, 7., 0.5);
    const auto unloaded = fleet.main().gaps.at(0).available_m;
    REQUIRE(fleet.limit("R2").through == 2);
    fleet.robot().geometry = loaded_robot();
    CHECK(fleet.main().gaps.at(0).available_m == Catch::Approx(unloaded - 0.35));
    CHECK(fleet.limit("R2").through == 1);
    fleet.moving(0, 7.5, 0.5);
    CHECK(fleet.limit("R2").through == 2);
}

TEST_CASE("Spacing applies to the whole proposed path including its stopping footprint", "[flow]") {
    auto map = corridor();
    map.sections.front().minimum_gap_m = 0.5;
    FlowFixture fleet(map);
    fleet.chain(2);
    fleet.moving(0, 7., 0.5);
    const auto limit = fleet.limit("R2");
    CHECK(limit.through == 1);
    CHECK(limit.reason == FlowReason::Spacing);
    CHECK(limit.blocker == "R1");
    fleet.moving(0, 7.6, 0.5);
    CHECK(fleet.limit("R2").through == 2);
}

TEST_CASE("Required separation counts only the remainder of profile clearances", "[flow]") {
    auto map = corridor();
    map.sections.front().minimum_gap_m = 0.7;
    FlowFixture fleet(map);
    auto profile = vehicle();
    profile.margins.clearance_m = 0.2;
    const auto env = fleet.planner.prepare_environment(fleet.environment.id, map, {profile}).value();
    fleet.chain(2);
    fleet.moving(1, 1., 1.);
    const auto result = fleet.planner.plan({env, fleet.snapshot, fleet.state}).value();
    CHECK(result.flow.sections[0].gaps.at(0).required_m.value() == Catch::Approx(0.3));
}

TEST_CASE("A fresh observation's age and vehicle dynamics do not change the required gap", "[flow]") {
    FlowFixture fleet;
    fleet.snapshot.minimum_robot_gap_m = 0.3;
    fleet.chain(2);
    fleet.moving(1, 1., 1.);
    const auto gap = fleet.main().gaps.at(0);
    CHECK(gap.required_m == 0.3);
    fleet.snapshot.now += 200ms;
    CHECK(fleet.main().gaps.at(0) == gap);
    auto& path = fleet.snapshot.executions[1];
    path.braking->possible_acceleration_mps2 = 1.;
    path.braking->guaranteed_deceleration_mps2 = 0.05;
    CHECK(fleet.main().gaps.at(0) == gap);
    path.braking.reset();
    path.observation->speed_mps.reset();
    CHECK(fleet.main().gaps.at(0) == gap);
    CHECK(fleet.limit("R2").through == 1);
}

TEST_CASE("A follower near its boundary still waits for the leader to clear the next node", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.moving(1, 2.8, 1.);
    const auto limit = fleet.limit("R2");
    CHECK(limit.reason == FlowReason::Occupied);
    CHECK(limit.through == 1);
    CHECK(limit.base_end == 1);
    fleet.moving(0, 7.5, 0.);
    CHECK(fleet.limit("R2").through == 2);
}

TEST_CASE("An excessive gap requirement flags the pair without shrinking issued rights", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.moving(1, 1., 1.);
    fleet.snapshot.minimum_robot_gap_m = 4.5;
    const auto result = fleet.plan().value();
    const auto& limit = result.flow.limits.at("R2");
    CHECK_FALSE(limit.through);
    CHECK(limit.reason == FlowReason::Spacing);
    CHECK(limit.blocker == "R1");
    CHECK(result.reservations.robots.at("R2").route->base_end == 1);
}

TEST_CASE("A missing observation cannot be replaced by a route speed limit", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.accept();
    fleet.snapshot.executions[1].observation.reset();
    CHECK_FALSE(fleet.main().gaps.at(0).required_m);
    CHECK_FALSE(fleet.limit("R2").through);
}

TEST_CASE("Reverse traffic uses the direction of travel even with unchanged body heading", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 10, 0);
    fleet.route("R2", 7, 0);
    CHECK(fleet.main().gaps.at(0).available_m == Catch::Approx(8.2 - 2 * fleet.execution().position_tolerance_m));
    fleet.report_origin_positions();
    const auto section = fleet.main();
    CHECK(section.phase == FlowPhase::Reverse);
    REQUIRE(section.gaps.size() == 1);
    CHECK(section.gaps[0].leader == "R2");
    CHECK(section.gaps[0].follower == "R1");
    CHECK(section.gaps[0].available_m == Catch::Approx(8.2));
    CHECK(fleet.limit("R1").through == 2);
}

TEST_CASE("The section distance follows the bend instead of a chord between robot centers", "[flow]") {
    auto map = corridor();
    for (std::size_t i = 2; i < map.nodes.size(); ++i) map.nodes[i].position = {3., 3. * (i - 1)};
    FlowFixture fleet(map);
    fleet.chain(2);
    CHECK(fleet.main().gaps.at(0).available_m == Catch::Approx(5.3 - 2 * fleet.execution().position_tolerance_m));
    fleet.report_origin_positions();
    const auto gap = fleet.main().gaps.at(0);
    CHECK(gap.available_m == Catch::Approx(5.3));
}

TEST_CASE("A lost leader holds the last confirmed footprint and its forward rights", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.accept();
    fleet.tick(5s);
    fleet.sample().connected = false;
    const auto result = fleet.plan().value();
    CHECK(result.flow.sections[0].phase == FlowPhase::Forward);
    CHECK_FALSE(result.flow.sections[0].gaps.at(0).required_m);
    CHECK(result.flow.limits.at("R2").reason == FlowReason::InsufficientData);
    CHECK_FALSE(result.flow.limits.at("R2").through);
    CHECK_FALSE(result.reservations.robots.at("R1").occupancy->confirmed);
}

TEST_CASE("Losing the middle robot does not erase it or disable a leader with a free exit", "[flow]") {
    FlowFixture fleet;
    fleet.chain(3);
    fleet.accept();
    fleet.tick(5s);
    fleet.snapshot.executions[1].observation.reset();
    const auto flow = fleet.flow();
    CHECK(flow.limits.at("R1").through == 6);
    CHECK_FALSE(flow.limits.at("R2").through);
    CHECK(flow.limits.at("R3").blocker == "R2");
    CHECK_FALSE(flow.limits.at("R3").through);
}

TEST_CASE("A duplicate or regressing report cannot move the tail forward", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.accept();
    CHECK(fleet.limit("R2").through == 1);
    fleet.moving(0, 7., 1.);
    CHECK_FALSE(fleet.limit("R2").through);
    --fleet.sample().sequence;
    CHECK_FALSE(fleet.limit("R2").through);
}

TEST_CASE("A required return from a dead end rules out the last otherwise available stop", "[flow]") {
    FlowFixture fleet;
    fleet.chain(2);
    fleet.moving(0, 7.5, 0.5);
    fleet.snapshot.required_exits.push_back({"R1", 0, location(6).area});
    CHECK(fleet.limit("R2").through == 1);
}

TEST_CASE("Permuting observations changes neither physical order nor proposed limits", "[flow]") {
    FlowFixture fleet;
    fleet.chain(5);
    const auto expected = fleet.flow();
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.executions);
    CHECK(fleet.flow() == expected);
}

} // namespace
} // namespace traffic_planning_core::test
