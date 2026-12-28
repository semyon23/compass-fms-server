#include "../support/ConflictFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("Crossing paths without common nodes have a forecast conflict but no issued blocker", "[conflicts]") {
    auto fleet = cross_traffic();
    const auto result = fleet.plan().value();
    CHECK(result.plans.empty());
    CHECK(result.blockers.empty());
    CHECK(result.conflicts.groups == Groups{{"R1", "R2"}});
    REQUIRE(result.conflicts.links.size() == 1);
    const auto& link = result.conflicts.links.front();
    REQUIRE(link.events.size() == 1);
    const auto& event = link.events.front();
    CHECK(event.kind == ConflictKind::Geometry);
    CHECK(event.first == ConflictVisit{Protection::Forecast, 1, true});
    CHECK(event.second == ConflictVisit{Protection::Forecast, 1, true});
    CHECK(event.overlap == TimeWindow{0ms, 6s});
    CHECK_FALSE(event.resource);
}

TEST_CASE("A future crossing in separate windows does not create a group", "[conflicts]") {
    auto fleet = cross_traffic();
    fleet.execution().operations = {{"unload", 0, 6s}};
    CHECK(fleet.plan()->conflicts.groups == Groups{{"R1"}, {"R2"}});
    fleet.execution().operations.front().duration = 5999ms;
    const auto graph = fleet.plan()->conflicts;
    CHECK(graph.groups == Groups{{"R1", "R2"}});
    CHECK(graph.links.at(0).events.at(0).overlap == TimeWindow{5999ms, 6s});
}

TEST_CASE("An unknown operation duration keeps the affected crossing connected", "[conflicts]") {
    auto fleet = cross_traffic();
    fleet.execution().operations = {{"unload", 0}};
    const auto graph = fleet.plan()->conflicts;
    REQUIRE(graph.links.size() == 1);
    CHECK_FALSE(graph.links.front().events.at(0).overlap);
    CHECK_FALSE(contains_kind(graph, ConflictKind::UnknownPosition));
}

TEST_CASE("An issued route still matters after its expected release time", "[conflicts]") {
    auto fleet = cross_traffic();
    fleet.execution().operations = {{"unload", 0, 1min}};
    fleet.snapshot.executions.back().base_end = 1;
    const auto result = fleet.plan().value();
    CHECK(result.blockers.at("R1").protection == Protection::Committed);
    REQUIRE(result.conflicts.links.size() == 1);
    const auto& events = result.conflicts.links.front().events;
    REQUIRE(events.size() == 1);
    CHECK(events.front().second == ConflictVisit{Protection::Committed, 1, true});
    CHECK(result.reservations.robots.at("R2").route->base_end == 1);
}

TEST_CASE("A missing command response remains a dependency until the rejection is confirmed", "[conflicts]") {
    auto fleet = cross_traffic();
    fleet.snapshot.executions.back().pending_extension = PendingExtension{"sent", 1};
    fleet.execution().operations = {{"unload", 0, 1min}};
    fleet.accept();
    fleet.snapshot.executions.back().pending_extension.reset();
    const auto graph = fleet.plan()->conflicts;
    REQUIRE(graph.links.size() == 1);
    CHECK(graph.links.front().events.at(0).second->protection == Protection::Pending);
    fleet.snapshot.executions.back().rejected_extension_id = "sent";
    CHECK(fleet.plan()->conflicts.links.empty());
    CHECK(fleet.state.reservations.robots.at("R2").route->pending.has_value());
}

TEST_CASE("Losing communication keeps a bounded route separate from unrelated traffic", "[conflicts]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {20, 20}});
    ReservationFixture road(map, 2);
    road.add_idle("R2", "B", {5, 0});
    road.add_idle("R3", "P", {20, 20});
    road.accept();
    road.sample().connected = false;
    const auto result = road.plan().value();
    CHECK_FALSE(result.reservations.robots.at("R1").occupancy->confirmed);
    CHECK(result.conflicts.groups == Groups{{"R1", "R2"}, {"R3"}});
    CHECK_FALSE(contains_kind(result.conflicts, ConflictKind::UnknownPosition));
}

TEST_CASE("Missing initial localization cannot prove that another group is independent", "[conflicts]") {
    auto fleet = cross_traffic();
    fleet.snapshot.executions.back().observation.reset();
    fleet.add_idle("R3", "N", {0, 3});
    const auto graph = fleet.plan()->conflicts;
    CHECK(graph.groups == Groups{{"R1", "R2", "R3"}});
    CHECK(contains_kind(graph, ConflictKind::UnknownPosition));
    CHECK_FALSE(link_between(graph, "R1", "R3"));
}

TEST_CASE("A named crossing links separated traffic only in the current snapshot", "[conflicts]") {
    auto map = straight();
    map.nodes.push_back({"P", {2, 4}});
    ReservationFixture fleet(map, 0);
    fleet.add_idle("R2", "P", {2, 4});
    CHECK(fleet.plan()->conflicts.links.empty());
    fleet.accept();
    fleet.snapshot.robots.pop_back();
    fleet.snapshot.conflict_zones["X"] = rectangle(1.5, -0.5, 2.5, 4.5);
    const auto graph = fleet.plan()->conflicts;
    REQUIRE(graph.links.size() == 1);
    const auto& event = graph.links.front().events.at(0);
    CHECK(event.resource == ResourceUse{ConflictZoneUse{"X"}});
    CHECK(event.second->protection == Protection::Occupied);
    fleet.snapshot.conflict_zones.clear();
    CHECK(fleet.plan()->conflicts.links.empty());
}

TEST_CASE("Separate approaches to a station use the same operation resource", "[conflicts]") {
    auto map = straight();
    map.nodes.push_back({"P", {4, 5}});
    map.stations.push_back({"dock", StationKind::Loading, {4, 2}, {"B", "P"}});
    ReservationFixture fleet(map, 0);
    fleet.add_idle("R2", "P", {4, 5});
    fleet.snapshot.robots.back().stationary->station_id = "dock";
    fleet.execution().station_visits[1] = "dock";
    const auto graph = fleet.plan()->conflicts;
    const auto& event = graph.links.at(0).events.at(0);
    CHECK(event.resource == ResourceUse{StationUse{"dock"}});
    CHECK(event.first == ConflictVisit{Protection::Forecast, 1});
    CHECK(event.second == ConflictVisit{Protection::Occupied, 0});
}

TEST_CASE("Grouping is independent of robot and execution input order", "[conflicts]") {
    auto fleet = cross_traffic();
    fleet.add_idle("R3", "N", {0, 3});
    const auto first = fleet.plan().value();
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.executions);
    const auto second = fleet.plan().value();
    CHECK(first.conflicts == second.conflicts);
    CHECK(first.reservations == second.reservations);
    CHECK(first.blockers == second.blockers);
    CHECK(first.motion.front() == second.motion.back());
}

TEST_CASE("Feedback stores facts without installing forecast or trial rights", "[conflicts]") {
    auto fleet = cross_traffic();
    const auto result = fleet.plan().value();
    REQUIRE_FALSE(result.conflicts.links.empty());
    const auto next = fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Applied}).value();
    CHECK(next.reservations == result.reservations);
    CHECK(next.reservations.robots.at("R1").route->base_end == 0);
    CHECK(next.reservations.robots.at("R2").route->base_end == 0);
    CHECK(fleet.planner.apply_feedback(next, result, {result.source, ApplicationStatus::Applied}).value() == next);
    CHECK(fleet.state == PlanningState{});
    CHECK(fleet.plan()->conflicts == result.conflicts);
}

} // namespace
} // namespace traffic_planning_core::test
