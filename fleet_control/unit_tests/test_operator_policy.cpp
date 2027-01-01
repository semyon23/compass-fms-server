#include "fleet/OperatorPolicy.hpp"

#include <catch2/catch_test_macros.hpp>

namespace fleet_control::planning {
namespace {

OperatorFacts ready() {
    return {.online = true, .fresh = true, .working_map = true, .synchronized = true,
            .localized = true, .paused = true, .safe_to_resume = true};
}

TEST_CASE("Online alone cannot release a robot after an interruption") {
    auto facts = ready();
    SECTION("offline") { facts.online = false; }
    SECTION("stale state") { facts.fresh = false; }
    SECTION("newer outage") { facts.recovering = true; }
    SECTION("held execution") { facts.synchronized = false; }
    SECTION("contradictory checkpoint") { facts.mismatch = true; }
    SECTION("replaced map") { facts.working_map = false; }
    const auto decision = decide_operator_actions(facts);
    CHECK_FALSE(decision.resume.empty());
    CHECK_FALSE(decision.position.empty());
    CHECK(decision.stage != "READY");
}

TEST_CASE("Initialization may restore localization only for a free robot") {
    auto facts = ready();
    facts.localized = false;
    auto decision = decide_operator_actions(facts);
    CHECK(decision.position.empty());
    CHECK(decision.resume == "POSITION_REQUIRED");
    facts.busy = true;
    CHECK(decide_operator_actions(facts).position == "ROBOT_BUSY");
}

TEST_CASE("Verified initial positioning does not authorize resuming during recovery") {
    auto facts = ready();
    facts.localized = false;
    facts.recovering = true;
    facts.synchronized = false;
    facts.initial_position = true;
    const auto decision = decide_operator_actions(facts);
    CHECK(decision.stage == "POSITION_REQUIRED");
    CHECK(decision.position.empty());
    CHECK(decision.resume == "POSITION_REQUIRED");
    SECTION("uncertain execution") {
        facts.mismatch = true;
        CHECK(decide_operator_actions(facts).position == "RECOVERY_MISMATCH");
    }
    SECTION("robot occupied") {
        facts.busy = true;
        CHECK(decide_operator_actions(facts).position == "ROBOT_BUSY");
    }
    SECTION("stale state") {
        facts.fresh = false;
        CHECK(decide_operator_actions(facts).position == "STATE_REQUIRED");
    }
}

TEST_CASE("Pausing is independent of route admission and resuming requires safety checks") {
    auto facts = ready();
    facts.busy = true;
    CHECK(decide_operator_actions(facts).resume.empty());
    facts.safe_to_resume = false;
    CHECK(decide_operator_actions(facts).resume == "RESUME_BLOCKED");
    facts.paused = false;
    facts.mismatch = true;
    auto decision = decide_operator_actions(facts);
    CHECK(decision.pause.empty());
    CHECK(decision.resume == "RECOVERY_MISMATCH");
    CHECK(decision.position == "ROBOT_BUSY");
}

} // namespace
} // namespace fleet_control::planning
