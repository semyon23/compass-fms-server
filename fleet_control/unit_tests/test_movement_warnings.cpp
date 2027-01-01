#include "alarms/MovementWarnings.hpp"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <string>

namespace fleet_control::alarms {
namespace {

using namespace std::chrono_literals;
namespace traffic = traffic_planning_core;

planning::movement::Status blocked(const std::string& map, const std::string& job) {
    planning::movement::Status status;
    status.map_id = map;
    status.source = traffic::SnapshotId{{map, 7, 1}, 1};
    status.at = 1s;
    status.blocked.push_back({job, "R6", "B", "R7", traffic::WaitReason::Occupied, false, true});
    return status;
}

TEST_CASE("Only prolonged idle or cyclic blockage raises an alarm at the same node") {
    MovementWarnings warnings;
    auto status = blocked("floor", "M");
    CHECK_FALSE(warnings.update(status).at(0).raise);
    status.at += 9999ms;
    ++status.source->sequence;
    CHECK_FALSE(warnings.update(status).at(0).raise);
    ++status.source->sequence;
    status.at += 1ms;
    SECTION("idle blocker") { CHECK(warnings.update(status).at(0).raise); }
    SECTION("normal queue") {
        status.blocked.front().owner_idle = false;
        CHECK_FALSE(warnings.update(status).at(0).raise);
    }
    SECTION("mutual wait") {
        status.blocked.front().owner_idle = false;
        status.blocked.front().cyclic = true;
        CHECK(warnings.update(status).at(0).raise);
    }
    SECTION("robot advanced") {
        status.blocked.front().node = "C";
        CHECK_FALSE(warnings.update(status).at(0).raise);
    }
    SECTION("the new map has its own sequence and clock for the wait") {
        ++status.source->environment.map_version;
        status.source->sequence = 1;
        CHECK_FALSE(warnings.update(status).at(0).raise);
    }
}

TEST_CASE("Incomplete or late movement reports cannot clear alarms on this or another map") {
    MovementWarnings warnings;
    auto floor = blocked("floor", "M");
    REQUIRE(warnings.update(floor).size() == 1);
    REQUIRE(warnings.update(blocked("annex", "N")).size() == 2);
    floor.blocked.clear();
    CHECK(warnings.update(floor).size() == 2);
    ++floor.source->sequence;
    auto missing = floor;
    missing.source.reset();
    CHECK(warnings.update(missing).size() == 2);
    const auto remaining = warnings.update(floor);
    REQUIRE(remaining.size() == 1);
    CHECK(remaining.front().mission == "N");
    CHECK(warnings.remove("annex").empty());
}

} // namespace
} // namespace fleet_control::alarms
