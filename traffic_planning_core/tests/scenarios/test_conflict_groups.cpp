#include "../support/ConflictFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A group grows from two to three and splits again after confirmed clearance", "[conflicts][groups]") {
    auto map = straight();
    map.nodes.insert(map.nodes.end(), {{"P", {2, 0.6}}, {"Q", {2, 1.1}}, {"S", {2, 4}}});
    ReservationFixture fleet(map, 0);
    fleet.add_idle("R2", "P", {2, 0.6});
    fleet.add_idle("R3", "S", {2, 4});
    const auto first = fleet.plan().value();
    REQUIRE(first.conflicts.groups == Groups{{"R1", "R2"}, {"R3"}});
    fleet.accept();
    const auto previous = fleet.state;
    auto& third = fleet.snapshot.robots.back();
    third.node_id = "Q";
    third.stationary->position = {2, 1.1};
    ++third.stationary->sequence;
    const auto joined = fleet.plan().value();
    CHECK(joined.conflicts.groups == Groups{{"R1", "R2", "R3"}});
    CHECK(joined.conflicts.links.size() == 2);
    CHECK_FALSE(link_between(joined.conflicts, "R1", "R3"));
    CHECK(joined.blockers.at("R1") == first.blockers.at("R1"));
    CHECK(fleet.state == previous);
    fleet.accept();
    third.node_id = "S";
    third.stationary->position = {2, 4};
    ++third.stationary->sequence;
    const auto split = fleet.plan().value();
    CHECK(split.conflicts == first.conflicts);
    CHECK(split.reservations.robots.at("R1") == first.reservations.robots.at("R1"));
    CHECK(split.motion.front().accepted == first.motion.front().accepted);
}

TEST_CASE("More than the first stationary obstacle contributes to the conflict graph", "[conflicts][groups]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {6, 0}});
    map.nodes.push_back({"Q", {10, 0}});
    ReservationFixture fleet(map);
    fleet.add_idle("R2", "P", {6, 0});
    fleet.add_idle("R3", "Q", {10, 0});
    const auto result = fleet.plan().value();
    CHECK(result.blockers.at("R1").owner == "R2");
    CHECK(result.conflicts.groups == Groups{{"R1", "R2", "R3"}});
    CHECK(link_between(result.conflicts, "R1", "R2"));
    CHECK(link_between(result.conflicts, "R1", "R3"));
    CHECK_FALSE(link_between(result.conflicts, "R2", "R3"));
    CHECK(result.plans.empty());
}

TEST_CASE("A pallet changes group membership even with no shared map resource", "[conflicts][groups]") {
    auto map = straight();
    map.nodes.push_back({"P", {2, 0.65}});
    ReservationFixture fleet(map, 0);
    fleet.add_idle("R2", "P", {2, 0.65});
    CHECK(fleet.plan()->conflicts.links.empty());
    fleet.snapshot.robots.back().geometry = loaded_robot();
    const auto graph = fleet.plan()->conflicts;
    CHECK(contains_kind(graph, ConflictKind::Geometry));
    CHECK(graph.groups == Groups{{"R1", "R2"}});
}

SippFixture detour_groups() {
    auto map = detour();
    map.nodes.insert(map.nodes.end(), {{"U", {3, 1}}, {"V", {3, 6}}, {"L", {1, 4}}, {"R", {5, 4}},
                                       {"P", {12, 12}}});
    map.edges.push_back({"uv", "U", "V"});
    map.edges.push_back({"lr", "L", "R"});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.add_idle("R2", "B", {3, 0});
    fleet.set_path("R3", "U", {"uv"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    fleet.set_path("R4", "L", {"lr"}, 0);
    fleet.add_idle("R5", "P", {12, 12});
    return fleet;
}

TEST_CASE("A SIPP detour waiting for a forecast joins both groups before selection", "[conflicts][sipp]") {
    auto fleet = detour_groups();
    const auto original = fleet.plan().value();
    REQUIRE(original.conflicts.groups == Groups{{"R1", "R2"}, {"R3", "R4"}, {"R5"}});
    fleet.accept();
    const auto before = fleet.state;
    const auto route = fleet.probe().value();
    CHECK(route.edges == std::vector<std::string>{"ac", "cd"});
    const auto& schedule = route.schedule.value();
    CHECK(schedule.waiting == 3s);
    CHECK(schedule.dependencies.empty());
    CHECK(schedule.conflicts.groups == Groups{{"R1", "R2", "R3", "R4"}, {"R5"}});
    const auto link = link_between(schedule.conflicts, "R1", "R3");
    REQUIRE(link);
    const auto& event = link->events.at(0);
    CHECK(event.first == ConflictVisit{Protection::Requested, 2, true});
    CHECK(event.second == ConflictVisit{Protection::Forecast, 1, true});
    CHECK(event.delayed_until == 5s);
    CHECK_FALSE(event.overlap);
    CHECK_FALSE(link_between(schedule.conflicts, "R1", "R4"));
    CHECK(fleet.plan()->conflicts == original.conflicts);
    CHECK(fleet.state == before);
}

TEST_CASE("A detour through an issued crossing keeps the old group and the protected leader", "[conflicts][sipp]") {
    auto fleet = detour_groups();
    fleet.snapshot.executions[1].base_end = 1;
    const auto before = fleet.plan().value();
    const auto schedule = fleet.probe().value().schedule.value();
    CHECK(schedule.conflicts.groups == Groups{{"R1", "R2", "R3", "R4"}, {"R5"}});
    REQUIRE_FALSE(schedule.dependencies.empty());
    CHECK(schedule.dependencies.front().owner == "R3");
    const auto link = link_between(schedule.conflicts, "R1", "R3");
    REQUIRE(link);
    CHECK(link->events.at(0).second->protection == Protection::Committed);
    CHECK(fleet.plan()->reservations == before.reservations);
    CHECK(fleet.snapshot.executions[1].base_end == 1);
}

TEST_CASE("A detour after the other group has passed can remain independent", "[conflicts][sipp]") {
    auto fleet = detour_groups();
    fleet.execution().operations.push_back({"delay", 0, 3s});
    const auto schedule = fleet.probe().value().schedule.value();
    CHECK(schedule.visits.at(1).departure == 5s);
    CHECK(schedule.waiting == 0ms);
    CHECK(schedule.conflicts.groups == Groups{{"R1", "R2"}, {"R3", "R4"}, {"R5"}});
}

TEST_CASE("A shared corridor connects separated followers without imposing exclusivity", "[conflicts][groups]") {
    auto map = timed_path();
    map.edges.push_back({"dc", "D", "C"});
    ReservationFixture fleet(map);
    fleet.set_path("R1", "A", {"ab"}, 1);
    fleet.set_path("R2", "C", {"cd"}, 0);
    const auto result = fleet.plan().value();
    CHECK(result.blockers.empty());
    CHECK(result.conflicts.groups == Groups{{"R1", "R2"}});
    CHECK(contains_kind(result.conflicts, ConflictKind::Following));
    CHECK_FALSE(contains_kind(result.conflicts, ConflictKind::Geometry));
    CHECK(result.motion.back().furthest_stop == 1);
}

TEST_CASE("Opposing flow and exclusive capacity remain distinct corridor conflicts", "[conflicts][groups]") {
    auto map = timed_path();
    map.edges.push_back({"dc", "D", "C"});
    const auto verify = [&](std::string origin, std::string edge, ConflictKind kind) {
        ReservationFixture fleet(map);
        fleet.set_path("R1", "A", {"ab"}, 1);
        fleet.set_path("R2", origin, {edge}, 0);
        const auto result = fleet.plan().value();
        CHECK(contains_kind(result.conflicts, kind));
        CHECK(result.blockers.at("R2").protection == Protection::Committed);
    };
    verify("D", "dc", ConflictKind::Opposing);
    map.sections = {{"one", {"ab", "bc", "cd"}, TrafficMode::Exclusive}};
    verify("C", "cd", ConflictKind::Exclusive);
}

SippFixture dead_end() {
    // Isolate the explicit required exit from the automatic merge restriction.
    SippFixture fleet({.nodes = {{"n021", {0, 0}}, {"n053", {4, 0}}, {"n079", {8, 0}}, {"n067", {4, 3}}},
                       .edges = {{"in", "n021", "n053"}, {"through", "n053", "n079"},
                                 {"out", "n067", "n053", {}, 0.}}});
    fleet.set_path("R1", "n021", {"in", "through"}, 0);
    fleet.add_idle("R2", "n067", {4, 3});
    fleet.snapshot.required_exits = {{"R2", 7, location(4).area}};
    return fleet;
}

TEST_CASE("An owned exit connects the occupant to a potential stop without barring passage", "[conflicts][exit]") {
    auto fleet = dead_end();
    const auto result = fleet.plan().value();
    CHECK(result.blockers.empty());
    CHECK(result.motion.front().visits.at(1).stop == StopReason::RequiredExit);
    CHECK(result.motion.front().furthest_stop == 2);
    CHECK(result.conflicts.groups == Groups{{"R1", "R2"}});
    const auto& events = result.conflicts.links.at(0).events;
    CHECK(std::ranges::any_of(events, [](const auto& event) {
        return event.kind == ConflictKind::RequiredExit && event.first == ConflictVisit{Protection::Forecast, 1} &&
               event.second == ConflictVisit{Protection::RequiredExit, 7};
    }));
    CHECK_FALSE(fleet.probe("n053"));
    const auto through = fleet.probe("n079").value();
    CHECK(through.schedule->visits.at(1).arrival == through.schedule->visits.at(1).departure);
    fleet.snapshot.required_exits.clear();
    CHECK(fleet.plan()->conflicts.links.empty());
    CHECK(fleet.probe("n053"));
}

TEST_CASE("An exit must not block its own owner or invent a dependency for anonymous areas", "[conflicts][exit]") {
    auto fleet = dead_end();
    fleet.snapshot.required_exits.front().robot_id = "R1";
    CHECK(fleet.plan()->conflicts.links.empty());
    CHECK(fleet.probe("n053"));
    fleet.context().required_exits.push_back(location(4).area);
    CHECK_FALSE(fleet.probe("n053"));
    CHECK(fleet.plan()->conflicts.links.empty());
}

TEST_CASE("Repeated exit visits have stable identities across snapshot order changes", "[conflicts][exit]") {
    auto fleet = dead_end();
    fleet.snapshot.required_exits.push_back({"R2", 3, location(4).area});
    const auto first = fleet.plan()->conflicts;
    std::ranges::reverse(fleet.snapshot.required_exits);
    CHECK(first == fleet.plan()->conflicts);
    const auto& events = first.links.at(0).events;
    CHECK(std::ranges::any_of(events, [](const auto& event) { return event.second->visit == 3; }));
    CHECK(std::ranges::any_of(events, [](const auto& event) { return event.second->visit == 7; }));
}

TEST_CASE("An exit without an identified participant or a footprint is rejected", "[conflicts][exit]") {
    auto fleet = dead_end();
    SECTION("missing owner") { fleet.snapshot.required_exits.front().robot_id = "missing"; }
    SECTION("empty area") { fleet.snapshot.required_exits.front().area = {}; }
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidReservation));
    CHECK(fleet.probe("n079") == std::unexpected(PlanningError::InvalidReservation));
}

} // namespace
} // namespace traffic_planning_core::test
