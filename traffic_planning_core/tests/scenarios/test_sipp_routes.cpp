#include "../support/SippFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("The waiting allowance covers every delay on one trip including transit", "[sipp][wait]") {
    auto map = timed_path();
    map.nodes[1] = transit("B", {5, 0});
    SippFixture fleet(map);
    fleet.block_lane("bc", {0ms, 9s});
    fleet.block_lane("cd", {0ms, 18s});
    const auto route = fleet.search_with_wait(7s).value();
    CHECK(route.travel_time == 15s);
    CHECK(route.schedule->waiting == 7s);
    CHECK(route.schedule->visits.front().departure == 4s);
    CHECK(route.schedule->visits.back().arrival == 22s);
    CHECK(fleet.search_with_wait(6999ms) == std::unexpected(PlanningError::NoRouteWithinWindow));
}

TEST_CASE("A longer approach to a common lane can still reach a later opening", "[sipp][choice]") {
    auto map = detour();
    map.nodes.push_back({"E", {9, 0}});
    map.nodes.push_back({"F", {12, 0}});
    map.edges.push_back({"de", "D", "E"});
    map.edges.push_back({"ef", "E", "F"});
    SippFixture fleet(map);
    fleet.block_lane("ef", {0ms, 14s});
    const auto route = fleet.search_with_wait(1s, "F").value();
    CHECK(route.edges == std::vector<std::string>{"ac", "cd", "de", "ef"});
    CHECK(route.schedule->waiting == 1s);
    CHECK(route.schedule->visits.back().arrival == 17s);
}

TEST_CASE("A short obstruction favours waiting and a long one favours the detour", "[sipp][choice]") {
    SippFixture fleet(detour());
    fleet.block_lane("bd", {0ms, 5s});
    const auto direct = fleet.search().value();
    CHECK(direct.edges == std::vector<std::string>{"ab", "bd"});
    CHECK(direct.travel_time == 6s);
    CHECK(direct.schedule->waiting == 2s);
    CHECK(direct.schedule->visits.at(1) == TimedVisit{3s, 5s});
    CHECK(direct.schedule->visits.back().arrival == 8s);
    CHECK(direct.cost_seconds == 8);
    fleet.block_lane("bd", {5s, 13s});
    const auto around = fleet.search().value();
    CHECK(around.edges == std::vector<std::string>{"ac", "cd"});
    CHECK(around.schedule->waiting == 0ms);
    CHECK(around.travel_time == 10s);
}

TEST_CASE("The 29.03 and 34.01 metre alternatives switch when the detour is delayed", "[sipp][choice]") {
    NetworkDefinition map{.nodes = {{"n044", {0, 0}}, {"n005", {10, 0}}, {"n023", {0, 2.49}},
                                    {"n078", {29.03, 0}}},
                          .edges = {{"direct", "n044", "n005"}, {"finish", "n005", "n078"},
                                    {"bypass", "n044", "n023"}, {"return", "n023", "n078", {{29.03, 2.49}}}}};
    SippFixture fleet(map);
    fleet.block_lane("direct", {0ms, 8s});
    const auto first = fleet.search("n078").value();
    CHECK(first.nodes.at(1) == "n023");
    CHECK(first.travel_time == 34010ms);
    fleet.block_lane("bypass", {0ms, 4s}, "R3");
    const auto second = fleet.search("n078").value();
    CHECK(second.nodes.at(1) == "n005");
    CHECK(second.travel_time == 29030ms);
    CHECK(second.schedule->waiting == 8s);
    CHECK(second.schedule->visits.back().arrival == 37030ms);
}

TEST_CASE("An indefinite closure permits a real detour but no invented departure", "[sipp][choice]") {
    SippFixture fleet(detour());
    fleet.block_lane("ab", {0ms});
    CHECK(fleet.search().value().nodes[1] == "C");
    fleet.block_lane("ac", {0ms});
    CHECK(fleet.search() == std::unexpected(PlanningError::RouteBlocked));
}

TEST_CASE("Wait before a non-stopping junction even when the next lane is free much later", "[sipp][wait]") {
    auto map = timed_path();
    SECTION("Transit") { map.nodes[1] = transit("B", {5, 0}); }
    SECTION("forbidden") { map.nodes[1].rules.stop = Permission::Forbidden; }
    SECTION("external conflict") {}
    SippFixture fleet(map);
    if (map.nodes[1].rules.usage != NodeUsage::Transit && map.nodes[1].rules.stop == Permission::Automatic) {
        fleet.snapshot.conflict_zones["crossing"] = rectangle(4.5, -0.5, 5.5, 0.5);
    }
    fleet.block_lane("bc", {0ms, 9s});
    const auto route = fleet.search().value();
    const auto& visits = route.schedule->visits;
    REQUIRE(visits.size() == 4);
    CHECK(visits[0] == TimedVisit{0ms, 4s});
    CHECK(visits[1] == TimedVisit{9s, 9s});
    CHECK(visits.back().arrival == 19s);
    CHECK(route.schedule->waiting == 4s);
    CHECK(route.schedule->reservations.at(1).interval == TimeWindow{4s, 9s});
}

TEST_CASE("A detour through an unsafe holding position may be traversed but cannot be used to wait", "[sipp][wait]") {
    SippFixture fleet;
    SECTION("mandatory exit") { fleet.context().required_exits.push_back(location(5).area); }
    SECTION("no stop polygon") { fleet.context().no_stop_areas.push_back(rectangle(4.5, -1, 5.5, 1)); }
    fleet.block_lane("bc", {0ms, 8s});
    const auto route = fleet.search().value();
    CHECK(route.schedule->visits[0].departure == 3s);
    CHECK(route.schedule->visits[1] == TimedVisit{8s, 8s});
}

TEST_CASE("The tail of a load changes where a wait can take place", "[sipp][wait]") {
    SippFixture fleet;
    fleet.context().no_stop_areas.push_back(rectangle(4.3, -0.1, 4.4, 0.1));
    fleet.block_lane("bc", {0ms, 8s});
    CHECK(fleet.search()->schedule->visits[0].departure == 0ms);
    fleet.robot().geometry = loaded_robot();
    const auto route = fleet.search().value();
    CHECK(route.schedule->visits[0].departure == 3s);
    CHECK(route.schedule->visits[1] == TimedVisit{8s, 8s});
}

TEST_CASE("A delay propagates back across every transit point without per-edge rounding", "[sipp][wait]") {
    for (int count : {7, 20, 49}) {
        CAPTURE(count);
        NetworkDefinition map;
        map.nodes.push_back({"A", {0, 0}});
        for (int i = 1; i <= count; ++i) {
            map.nodes.push_back(transit("t" + std::to_string(i), {double(i) / (count + 1), 0}));
        }
        map.nodes.push_back({"D", {1, 0}});
        for (std::size_t i = 1; i < map.nodes.size(); ++i) {
            map.edges.push_back({std::to_string(i), map.nodes[i - 1].id, map.nodes[i].id});
        }
        SippFixture fleet(map);
        fleet.robot().max_speed_mps = 3;
        fleet.block_node("D", {0ms, 1333ms});
        const auto route = fleet.search().value();
        CHECK(route.travel_time == 333ms);
        CHECK(route.schedule->waiting == 1s);
        CHECK(route.schedule->visits.front().departure == 1s);
        CHECK(route.schedule->visits.back().arrival == 1333ms);
        CHECK(route.edges.size() == map.edges.size());
        for (int i = 1; i <= count; ++i) {
            const auto& visit = route.schedule->visits[i];
            CHECK(visit.arrival == visit.departure);
        }
    }
}

TEST_CASE("A future node reservation splits visits into different safe intervals", "[sipp][windows]") {
    SippFixture fleet;
    fleet.block_node("B", {6s, 10s});
    fleet.block_lane("bc", {0ms, 8s});
    const auto route = fleet.search().value();
    CHECK(route.schedule->visits[0].departure == 5s);
    CHECK(route.schedule->visits[1] == TimedVisit{10s, 10s});
    CHECK(route.schedule->visits.back().arrival == 20s);
}

TEST_CASE("Waiting at the start cannot cross a later obstruction there", "[sipp][windows]") {
    SippFixture fleet;
    fleet.block_node("A", {2s, 3s});
    fleet.block_lane("ab", {0ms, 4s});
    CHECK(fleet.search() == std::unexpected(PlanningError::NoRouteWithinWindow));
    fleet.block_node("A", {0ms, 1s});
    CHECK(fleet.search() == std::unexpected(PlanningError::StartBlocked));
}

TEST_CASE("A gap in a lane restricts the whole approach to a transit node", "[sipp][windows]") {
    auto map = timed_path();
    map.nodes[1] = transit("B", {5, 0});
    SippFixture fleet(map);
    fleet.block_lane("ab", {5s, 7s});
    fleet.block_lane("bc", {0ms, 6s});
    const auto route = fleet.search().value();
    CHECK(route.schedule->visits[0].departure == 7s);
    CHECK(route.schedule->visits[1] == TimedVisit{12s, 12s});
}

TEST_CASE("Leaving a lane exactly when another occupation begins is allowed", "[sipp][windows]") {
    SippFixture fleet;
    fleet.block_lane("ab", {5s, 15s});
    CHECK(fleet.search()->schedule->waiting == 0ms);
    fleet.block_node("B", {5s, 7s});
    CHECK(fleet.search()->schedule->visits[0].departure == 15s);
}

TEST_CASE("A temporary gap at the destination is insufficient for indefinite holding", "[sipp][goal]") {
    SippFixture fleet;
    fleet.block_node("D", {18s, 20s});
    const auto route = fleet.search().value();
    CHECK(route.schedule->visits.back().arrival == 20s);
    CHECK_FALSE(route.schedule->reservations.back().interval->end);
    CHECK_FALSE(fleet.search("D", 19s));
}

TEST_CASE("Different entry penalties retain a slower cheaper label after a merge", "[sipp][cost]") {
    NetworkDefinition map{.nodes = {{"A", {0, 0}}, {"B", {4, 0}}, {"C", {7, 0}}, {"D", {10, 0}}},
                          .edges = {{"fast", "A", "B", {}, 1., 1.}, {"slow", "A", "B", {}, 0.5},
                                    {"merge", "B", "C"}, {"finish", "C", "D"}}};
    SippFixture fleet(map);
    CHECK(fleet.search()->edges[0] == "fast");
    fleet.block_lane("finish", {0ms, 15s});
    const auto route = fleet.search().value();
    CHECK(route.edges.front() == "slow");
    CHECK(route.schedule->visits.back().arrival == 18s);
    CHECK(route.schedule->waiting == 4s);
    CHECK(route.cost_seconds == Catch::Approx(18.));
}

TEST_CASE("The whole swept path participates in temporal crossing checks", "[sipp][geometry]") {
    SippFixture fleet;
    fleet.block(location(2.5), {2s, 6s});
    const auto route = fleet.search().value();
    CHECK(route.schedule->visits[0].departure == 6s);
    CHECK(route.schedule->visits[1].arrival == 11s);
}

TEST_CASE("A scheduled operation at one station approach also protects the other", "[sipp][station]") {
    auto map = timed_path();
    map.stations.push_back({"dock", StationKind::Loading, {10, 1}, {"C", "D"}});
    SippFixture fleet(map);
    auto dock = location(100);
    dock.resources.emplace_back(StationUse{"dock"});
    fleet.block(dock, {0ms, 17s});
    const auto route = fleet.search("dock").value();
    CHECK(route.nodes.back() == "C");
    CHECK(route.schedule->visits.back().arrival == 17s);
    CHECK(uses(route.schedule->reservations.back().space, StationUse{"dock"}));
}

} // namespace
} // namespace traffic_planning_core::test
