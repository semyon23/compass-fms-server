#include "../support/AdmissionFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("Base selection is explicit and never installs a proposed extension", "[admission]") {
    SippFixture fleet;
    fleet.execution().base_end = 1;
    request_move(fleet, "R1", "D");
    const auto assessment = coordinate(fleet).value();
    const auto result = select_base(fleet);
    REQUIRE(result.plans.size() == 1);
    const auto& plan = result.plans.front();
    CHECK(plan.request_id == "move-R1");
    CHECK(plan.execution == fleet.execution().id);
    CHECK(plan.decision == Decision::Extend);
    CHECK(plan.previous_end == 1);
    CHECK(plan.base_end == 3);
    CHECK(plan.origin == "A");
    CHECK(plan.edges == fleet.execution().edges);
    CHECK(plan.arrival_at == 15s);
    CHECK(plan.distance_m == 12);
    CHECK(plan.speed_limits_mps == std::vector<double>{0.5, 1.});
    REQUIRE(plan.required.size() == 4);
    CHECK(plan.required.front().visit == 2);
    CHECK(uses(plan.required.back(), NodeUse{"D"}));
    CHECK(uses(plan.required.back(), LaneUse{fleet.environment.network().edges.at("cd").lane}));
    CHECK(result.reservations == assessment.reservations);
    CHECK(result.motion == assessment.motion);
    CHECK(result.proposals == assessment.proposals);
    CHECK(assessment.plans.empty());
    CHECK(fleet.execution().base_end == 1);
    CHECK(fleet.state == PlanningState{});
    CHECK(select_base(fleet).plans == result.plans);
}

TEST_CASE("Starting a parked robot needs an assigned target and confirmed surroundings", "[admission]") {
    SippFixture fleet;
    start_from_rest(fleet, "D");
    SECTION("ready") {
        const auto result = select_base(fleet);
        const auto& plan = result.plans.at(0);
        CHECK(plan.decision == Decision::Start);
        CHECK_FALSE(plan.execution);
        CHECK(plan.base_end == 3);
        CHECK(plan.previous_end == 0);
        CHECK(plan.edges == std::vector<std::string>{"ab", "bc", "cd"});
        CHECK(plan.required.size() == 6);
        CHECK(plan.speed_limits_mps == std::vector<double>{1., 0.5, 1.});
        CHECK_FALSE(result.reservations.robots.at("R1").route);
        CHECK(result.motion.empty());
        CHECK(fleet.snapshot.executions.empty());
        CHECK(fleet.robot().stationary.has_value());
    }
    SECTION("the initial grant uses the configured length") {
        const AdmissionOptions policy{.horizon = BaseHorizon{4., 2., 200ms}};
        const auto plan = choice(fleet, "R1", policy);
        CHECK(plan.decision == Decision::Start);
        CHECK(plan.base_end == 1);
    }
    SECTION("passive robot") {
        fleet.snapshot.movements.clear();
        CHECK(select_base(fleet).plans.empty());
    }
    SECTION("stale position") {
        fleet.snapshot.now += 501ms;
        CHECK(choice(fleet).decision == Decision::InsufficientData);
        CHECK(choice(fleet).required.empty());
    }
}

TEST_CASE("An unexecuted PBS detour is recomputed against the full geometry and current closure", "[admission]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.context().first_blocked_edge = 0;
    request_move(fleet, "R1", "D");
    const auto result = select_base(fleet);
    const auto& plan = result.plans.at(0);
    CHECK(plan.decision == Decision::Reroute);
    CHECK(plan.edges == std::vector<std::string>{"ac", "cd"});
    CHECK(plan.base_end == 2);
    REQUIRE(plan.required.size() == 4);
    CHECK(uses(plan.required.front(), LaneUse{fleet.environment.network().edges.at("ac").lane}));
    CHECK(fleet.execution().edges.front() == "ab");
    CHECK(result.flow.limits.at("R1").through == 0);
}

TEST_CASE("Two crossing requests cannot both get the same physical space even at disjoint times", "[admission]") {
    auto fleet = pbs_crossing();
    const auto result = select_base(fleet);
    REQUIRE(result.plans.size() == 2);
    CHECK(result.plans[0].base_end == 1);
    CHECK(result.plans[1].base_end == 0);
    CHECK(result.plans[1].decision == Decision::Wait);
    CHECK(result.plans[1].required.empty());
    CHECK(result.plans[1].blocker == "R1");
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.executions);
    std::ranges::reverse(fleet.snapshot.movements);
    CHECK(select_base(fleet).plans == result.plans);
}

} // namespace
} // namespace traffic_planning_core::test
