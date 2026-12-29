#include "../support/ReservationFixture.hpp"
#include "reservations/SafeIntervals.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;
using reservations::Calendar;
using reservations::complement;

TEST_CASE("Safe intervals merge unsorted nested overlapping and adjacent reservations", "[sipp][windows]") {
    const auto windows = complement({{10s, 12s}, {3s, 4s}, {2s, 5s}, {5s, 7s}, {9s, 11s}}, 1s);
    CHECK(windows == std::vector<TimeWindow>{{1s, 2s}, {7s, 9s}, {12s}});
    CHECK(complement({}, 3s) == std::vector<TimeWindow>{{3s}});
}

TEST_CASE("An unknown end removes the tail without an artificial retry time", "[sipp][windows]") {
    CHECK(complement({{6s}, {3s, 4s}, {7s, 9s}}, 1s) == std::vector<TimeWindow>{{1s, 3s}, {4s, 6s}});
    CHECK(complement({{2s}}, 3s).empty());
    CHECK(complement({{2s, 3s}}, 3s) == std::vector<TimeWindow>{{3s}});
    CHECK(complement({{3s, 3s}}, 0ms).empty());
}

TEST_CASE("The interval complement agrees with a millisecond occupancy oracle", "[sipp][windows]") {
    for (int mask = 0; mask < 256; ++mask) {
        std::vector<TimeWindow> occupied;
        for (int i = 7; i >= 0; --i) {
            if (mask & (1 << i)) occupied.push_back({Milliseconds{i}, Milliseconds{i + 1}});
        }
        const auto windows = complement(occupied, 0ms);
        for (int i = 0; i < 8; ++i) {
            const TimeWindow sample{Milliseconds{i}, Milliseconds{i + 1}};
            const auto open = std::ranges::count_if(windows, [&](auto w) { return w.overlaps(sample); });
            REQUIRE(open == ((mask & (1 << i)) ? 0 : 1));
        }
    }
}

TEST_CASE("A probe ignores its own reservations and retains every other owner", "[sipp][windows]") {
    ReservationTable table;
    for (auto id : {"R1", "R2", "R3"}) table.robots[id].unbounded = false;
    auto area = location(2);
    table.robots["R1"].planned.push_back({area, TimeWindow{0ms}});
    table.robots["R2"].planned.push_back({area, TimeWindow{1s, 3s}});
    table.robots["R3"].planned.push_back({area, TimeWindow{2s, 5s}});
    const auto view = Calendar(table, "R1", 0ms).availability(area);
    CHECK(view.free == std::vector<TimeWindow>{{0ms, 1s}, {5s}});
    CHECK(view.dependencies.empty());
    table.robots["R2"].planned.front().interval.reset();
    CHECK(Calendar(table, "R1", 0ms).availability(area).free.empty());
}

TEST_CASE("A committed crossing can have a forecast but stays protected now", "[sipp][windows]") {
    ReservationFixture fleet(timed_path(), 2);
    const auto table = fleet.table();
    const auto original = table;
    const auto space = location(2);
    const auto view = Calendar(table, "R2", 4s).availability(space);
    CHECK(view.free == std::vector<TimeWindow>{{9s}});
    REQUIRE(view.dependencies.size() == 1);
    CHECK(view.dependencies.front().owner == "R1");
    CHECK(view.dependencies.front().protection == Protection::Committed);
    CHECK(table.blocker("R2", space));
    CHECK(table == original);
}

TEST_CASE("A hard claim blocks the time before its predicted entry as well", "[sipp][windows]") {
    ReservationFixture fleet(timed_path(), 2);
    const auto table = fleet.table();
    CHECK(Calendar(table, "R2", 4s).availability(location(6.5)).free == std::vector<TimeWindow>{{15s}});
    CHECK(Calendar(table, "R2", 4s).availability(location(11)).free ==
          std::vector<TimeWindow>{{4s, 15s}, {19s}});
}

TEST_CASE("The base endpoint stays occupied even when a later departure is forecast", "[sipp][windows]") {
    ReservationFixture fleet;
    const auto table = fleet.table();
    CHECK(Calendar(table, "R2", 4s).availability(location(5)).free.empty());
    CHECK(Calendar(table, "R2", 4s).availability(location(0)).free == std::vector<TimeWindow>{{9s}});
}

TEST_CASE("A lost robot or outstanding command cannot gain a timed exit", "[sipp][windows]") {
    ReservationFixture fleet;
    fleet.execution().pending_extension = PendingExtension{"pending", 2};
    fleet.accept();
    CHECK(Calendar(fleet.state.reservations, "R2", 4s).availability(location(6.5)).free.empty());
    fleet.sample().connected = false;
    const auto table = fleet.table();
    const Calendar calendar(table, "R2", 4s);
    CHECK(calendar.availability(location(0)).free.empty());
    CHECK(calendar.availability(location(3)).free.empty());
    CHECK(calendar.availability(location(8)).free.empty());
    CHECK(calendar.availability(location(12)).free == std::vector<TimeWindow>{{4s}});
}

TEST_CASE("A forecast exit is scoped to a confirmed visit in a single SIPP search", "[sipp][joint]") {
    ReservationTable table;
    auto& leader = table.robots["front"];
    leader.unbounded = false;
    const auto gate = location(4);
    leader.occupancy = Occupancy{gate, 0ms, true, StationaryObservation{1, 0ms, 1s, {4, 0}}};
    const reservations::ForecastExit leave{"front", 0, 3s};
    const Calendar forecast(table, "rear", 0ms, {}, {&leave, 1});
    CHECK(forecast.availability(gate).free == std::vector<TimeWindow>{{3s}});
    CHECK(Calendar(table, "rear", 0ms).availability(gate).free.empty());
    CHECK(table.blocker("rear", gate)->owner == "front");
    SECTION("outdated observation") { leader.occupancy->confirmed = false; }
    SECTION("different visit") { ++leader.occupancy->space.visit; }
    SECTION("pending command") {
        leader.route.emplace();
        leader.route->pending = PendingExtension{"cmd", 1};
    }
    SECTION("different protected area at the same visit") {
        leader.committed.push_back({gate});
    }
    SECTION("another robot holds the gate") {
        auto& third = table.robots["third"];
        third.unbounded = false;
        third.planned.push_back({gate, TimeWindow{0ms}});
    }
    CHECK(forecast.availability(gate).free.empty());
}

TEST_CASE("Near the clock limit no integer endpoint is silently recycled", "[sipp][windows]") {
    const auto end = Milliseconds::max();
    CHECK(complement({{end - 3ms, end - 1ms}}, end - 4ms) ==
          std::vector<TimeWindow>{{end - 4ms, end - 3ms}, {end - 1ms}});
}

} // namespace
} // namespace traffic_planning_core::test
