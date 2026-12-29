#include "../support/SippFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

// Часы кратны секунде. Перебираем все отправления без поиска по интервалам.
bool busy(unsigned mask, unsigned second) {
    return (mask & (1u << second)) != 0;
}

std::optional<Milliseconds> exhaustive_arrival(unsigned entry, unsigned junction, unsigned exit, bool can_wait) {
    std::optional<Milliseconds> best;
    for (unsigned first = 0; first <= 4; ++first) {
        if (busy(entry, first)) continue;
        for (unsigned second = first + 1; second <= 5; ++second) {
            if (busy(junction, second)) break;
            if (!busy(exit, second)) {
                const Milliseconds arrival = std::chrono::seconds{second + 1};
                if (!best || arrival < *best) best = arrival;
            }
            if (!can_wait) break;
        }
    }
    return best;
}

TEST_CASE("Safe interval search agrees with exhaustive departures on 1024 small schedules", "[sipp][reference]") {
    for (const bool can_wait : {false, true}) {
        NetworkDefinition map{.nodes = {{"A", {0, 0}}, {"B", {1, 0}}, {"D", {2, 0}}},
                              .edges = {{"ab", "A", "B"}, {"bd", "B", "D"}}};
        if (!can_wait) map.nodes[1].rules.stop = Permission::Forbidden;
        SippFixture fleet(map);
        for (unsigned code = 0; code < 512; ++code) {
            const unsigned entry = code & 7;
            const unsigned junction = ((code >> 3) & 7) << 1;
            const unsigned exit = ((code >> 6) & 7) << 2;
            CAPTURE(entry, junction, exit, can_wait);
            fleet.obstacles.robots.clear();
            for (unsigned t = 0; t <= 4; ++t) {
                const TimeWindow span{std::chrono::seconds{t}, std::chrono::seconds{t + 1}};
                if (busy(entry, t)) fleet.block_lane("ab", span);
                if (busy(junction, t)) fleet.block_node("B", span);
                if (busy(exit, t)) fleet.block_lane("bd", span);
            }
            const auto best = exhaustive_arrival(entry, junction, exit, can_wait);
            const auto route = fleet.search("D", 6s);
            REQUIRE(route.has_value() == best.has_value());
            if (!route) continue;
            const auto& visits = route->schedule->visits;
            REQUIRE(visits.back().arrival == *best);
            REQUIRE(visits[1].arrival == *visits[0].departure + 1s);
            REQUIRE(visits[2].arrival == *visits[1].departure + 1s);
            if (!can_wait) REQUIRE(visits[1].arrival == visits[1].departure);
            for (const auto& plan : route->schedule->reservations) {
                REQUIRE(fleet.obstacles.forecasts("R1", plan.space, *plan.interval).empty());
            }
        }
    }
}

TEST_CASE("A later approach to the same merge can continue without stopping in the junction", "[sipp][reference]") {
    NetworkDefinition map{.nodes = {{"A", {0, 0}}, {"B", {2, 0}}, {"C", {4, 0}}, {"D", {6, 0}}},
                          .edges = {{"fast", "A", "B"}, {"slow", "A", "B", {}, 0.5},
                                    {"bc", "B", "C"}, {"cd", "C", "D"}}};
    for (int i = 0; i < 3; ++i) map.nodes[i].rules.stop = Permission::Forbidden;
    SippFixture fleet(map);
    fleet.block_lane("cd", {0ms, 6s});
    const auto route = fleet.search().value();
    CHECK(route.edges.front() == "slow");
    CHECK(route.schedule->waiting == 0ms);
    CHECK(route.schedule->visits.back().arrival == 8s);
}

TEST_CASE("A late start near the maximum clock value cannot wrap the arrival", "[sipp][reference]") {
    SippFixture fleet;
    fleet.advance(Milliseconds::max() - 15001ms);
    const auto deadline = Milliseconds::max() - 1ms;
    CHECK(fleet.probe("D", deadline).value().schedule->visits.back().arrival == deadline);
    CHECK(fleet.probe("D", deadline - 1ms) == std::unexpected(PlanningError::NoRouteWithinWindow));
}

TEST_CASE("A goal inside a required exit is blocked even when its incoming lane is clear", "[sipp][reference]") {
    SippFixture fleet;
    fleet.context().required_exits.push_back(location(12).area);
    CHECK(fleet.probe() == std::unexpected(PlanningError::RouteBlocked));
}

TEST_CASE("The reverse direction of a physical lane uses the same calendar", "[sipp][reference]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"D", {5, 0}}},
                       .edges = {{"out", "A", "D"}, {"back", "D", "A"}}});
    fleet.block_lane("back", {0ms, 4s});
    CHECK(fleet.search().value().schedule->visits.front().departure == 4s);
}

TEST_CASE("A safe gap after a future obstruction may require leaving and returning to a node", "[sipp][reference]") {
    NetworkDefinition map{.nodes = {{"A", {0, 0}}, {"B", {1, 0}}, {"P", {1, 1}}, {"D", {2, 0}}},
                          .edges = {{"ab", "A", "B"}, {"bp", "B", "P"}, {"pb", "P", "B"}, {"bd", "B", "D"}}};
    SippFixture fleet(map);
    fleet.block_node("A", {1s});
    fleet.block_node("B", {2s, 4s});
    fleet.block_lane("bd", {0ms, 5s});
    const auto route = fleet.search().value();
    CHECK(route.nodes == std::vector<std::string>{"A", "B", "P", "B", "D"});
    // B is a junction. Wait in the pocket until bd is free, then pass B without stopping.
    CHECK(route.schedule->visits[2].departure == 4s);
    CHECK(route.schedule->visits[3].arrival == 5s);
    CHECK(route.schedule->visits[3].departure == 5s);
    CHECK(route.schedule->visits.back().arrival == 6s);
    CHECK(route.schedule->reservations[2].space.visit == 1);
    CHECK(route.schedule->reservations[6].space.visit == 3);
}

} // namespace
} // namespace traffic_planning_core::test
