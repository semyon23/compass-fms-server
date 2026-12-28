#include "../support/ReservationFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("Reservation windows are half-open and reject negative or empty durations", "[reservations]") {
    const TimeWindow first{1s, 2s};
    CHECK(first.valid());
    CHECK_FALSE(first.overlaps({2s, 3s}));
    CHECK_FALSE(first.overlaps({0ms, 1s}));
    CHECK(first.overlaps({1999ms, 3s}));
    CHECK_FALSE(TimeWindow{-1ms, 0ms}.valid());
    CHECK_FALSE(TimeWindow{3s, 2s}.valid());
    CHECK_FALSE(TimeWindow{2s, 2s}.valid());
}

TEST_CASE("An unknown exit does not wrap at the end of the clock", "[reservations]") {
    const TimeWindow open{5s};
    CHECK(open.overlaps({Milliseconds::max()}));
    CHECK(open.overlaps({4s}));
    CHECK_FALSE(open.overlaps({1s, 5s}));
    CHECK(TimeWindow{Milliseconds::max()}.valid());
}

TEST_CASE("The forecast and the authority to move are independent", "[reservations]") {
    ReservationTable table;
    auto& owner = table.robots["R1"];
    owner.unbounded = false;
    auto point = location(1, 0, 3);
    owner.planned.push_back({point, TimeWindow{1s, 2s}});
    CHECK_FALSE(table.blocker("R2", point));
    CHECK(table.forecasts("R2", point, {1s, 2s}).size() == 1);
    CHECK(table.forecasts("R2", point, {2s}).empty());
    CHECK(table.forecasts("R1", point, {1s}).empty());
    owner.committed.push_back({point});
    CHECK(table.blocker("R2", point)->protection == Protection::Committed);
    owner.planned.clear();
    CHECK(table.blocker("R2", point)->owner_visit == 3);
    CHECK_FALSE(table.blocker("R1", point));
}

TEST_CASE("Conflicting forecasts keep repeated visits distinct", "[reservations]") {
    ReservationTable table;
    auto& owner = table.robots["R1"];
    owner.planned = {{location(3, 0, 1), TimeWindow{1s, 2s}}, {location(3, 0, 3), TimeWindow{4s, 6s}}};
    CHECK(table.forecasts("R2", location(3), {1s, 7s}).size() == 2);
    CHECK(table.forecasts("R2", location(3), {2s, 4s}).empty());
    CHECK(table.forecasts("R2", location(3), {5s}).at(0).owner_visit == 3);
    owner.planned.back().interval.reset();
    CHECK(table.forecasts("R2", location(3), {7s}).size() == 1);
}

TEST_CASE("A physical overlap matters even with unrelated resource identifiers", "[reservations]") {
    ReservationTable table;
    auto& robot = table.robots["R1"];
    robot.unbounded = false;
    auto a = location(0);
    a.resources = {StationUse{"dock"}};
    robot.occupancy = Occupancy{a, 0ms, true};
    auto b = location(0.8);
    b.resources = {LaneUse{4}};
    CHECK(table.blocker("R2", b)->protection == Protection::Occupied);
    CHECK_FALSE(table.blocker("R2", location(0.81)));
}

TEST_CASE("A shared logical resource also protects separated positions", "[reservations]") {
    ReservationTable table;
    auto& robot = table.robots["R1"];
    robot.unbounded = false;
    auto a = location(0);
    auto b = location(10);
    SECTION("node") { a.resources = b.resources = {NodeUse{"C"}}; }
    SECTION("lane") { a.resources = b.resources = {LaneUse{0}}; }
    SECTION("station") { a.resources = b.resources = {StationUse{"dock"}}; }
    SECTION("crossing") { a.resources = b.resources = {ConflictZoneUse{"X"}}; }
    SECTION("opposite flow") {
        a.resources = {SectionUse{0, true, false}};
        b.resources = {SectionUse{0, false, false}};
    }
    robot.committed.push_back({a, "update"});
    CHECK(table.blocker("R2", b)->protection == Protection::Pending);
}

TEST_CASE("Section direction is independent from the occupancy of individual lanes", "[reservations]") {
    ReservationTable table;
    auto& robot = table.robots["R1"];
    robot.unbounded = false;
    auto a = location(0);
    auto b = location(10);
    a.resources = {SectionUse{1, true, false}, LaneUse{0}};
    b.resources = {SectionUse{1, true, false}, LaneUse{1}};
    robot.committed.push_back({a});
    CHECK_FALSE(table.blocker("R2", b));
    b.resources = {SectionUse{1, true, true}};
    CHECK(table.blocker("R2", b));
    b.resources = {SectionUse{2, false, true}};
    CHECK_FALSE(table.blocker("R2", b));
}

TEST_CASE("A conflict on the last resource leaves the complete batch unchanged", "[reservations]") {
    ReservationTable table;
    auto& previous = table.robots["R1"];
    previous.unbounded = false;
    previous.committed.push_back({location(12)});
    const auto original = table;
    const std::vector<SpaceRequest> requests{{"R2", location(0)}, {"R2", location(5)}, {"R2", location(12, 0, 3)}};
    const auto conflict = table.check_batch(requests);
    REQUIRE(conflict);
    CHECK(conflict->owner == "R1");
    CHECK(conflict->requested_visit == 3);
    CHECK(table == original);
    CHECK_FALSE(table.blocker("R3", location(5)));
}

TEST_CASE("Two simultaneous requests cannot both pass an empty crossing", "[reservations]") {
    const ReservationTable table;
    std::vector<SpaceRequest> requests{{"R1", location(2)}, {"R2", location(2)}};
    REQUIRE(table.check_batch(requests));
    CHECK(table.check_batch(requests)->protection == Protection::Requested);
    requests[1].robot_id = "R1";
    CHECK_FALSE(table.check_batch(requests));
    requests[1] = {"R2", location(5)};
    CHECK_FALSE(table.check_batch(requests));
}

TEST_CASE("An unbounded position or an empty footprint blocks a space request", "[reservations]") {
    ReservationTable table;
    table.robots.try_emplace("lost");
    CHECK(table.blocker("R1", location(4))->protection == Protection::Unknown);
    CHECK(table.blocker("lost", {})->protection == Protection::Unknown);
}

} // namespace
} // namespace traffic_planning_core::test
