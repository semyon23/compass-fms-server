#include "../support/ConflictFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

struct Pair {
    ReservationTable table;
    PlannedReservation a{location(0, 0, 1), TimeWindow{1s, 4s}};
    PlannedReservation b{location(20, 0, 5), TimeWindow{3s, 6s}};

    ConflictGraph graph() {
        table.robots["A"].unbounded = table.robots["B"].unbounded = false;
        table.robots["A"].planned = {a};
        table.robots["B"].planned = {b};
        return conflicts::detect(table, 0ms, {});
    }

    ConflictEvent single_event() {
        const auto result = graph();
        REQUIRE(result.links.size() == 1);
        REQUIRE(result.links.front().events.size() == 1);
        return result.links.front().events.front();
    }
};

TEST_CASE("PBS only orders simultaneous occupations of incompatible space", "[conflicts][pbs]") {
    Pair pair;
    pair.a.space.resources = pair.b.space.resources = {SectionUse{7, true, false}};
    const auto overlap = [&] { return conflicts::first_blocking_overlap({&pair.a, 1}, {&pair.b, 1}); };
    CHECK_FALSE(overlap());

    pair.b.space.resources = {SectionUse{7, false, false}};
    REQUIRE(overlap());
    CHECK(overlap()->begin == 3s);
    pair.b.space = location(0, 0, 5);
    pair.b.space.resources = pair.a.space.resources;
    REQUIRE(overlap());
    pair.b.interval = TimeWindow{4s};
    pair.b.delayed_entry = true;
    CHECK_FALSE(overlap());
    pair.b.interval.reset();
    CHECK_FALSE(overlap());
    pair.a.interval.reset();
    CHECK_FALSE(overlap());
}

TEST_CASE("PBS breaks ties between visits in the same order as the full graph", "[conflicts][pbs]") {
    PlannedReservation lane{location(0, 0, 2), TimeWindow{1s, 5s}};
    lane.space.resources = {LaneUse{7}};
    const PlannedReservation node{location(0, 0, 2), TimeWindow{3s, 6s}};
    const PlannedReservation other{location(0, 0, 8), TimeWindow{3s}};
    const std::vector first{lane, node};
    const std::vector second{other};
    const auto overlap = conflicts::first_blocking_overlap(first, second);
    REQUIRE(overlap);
    CHECK(overlap->begin == 3s);
    CHECK(overlap->first == ConflictVisit{Protection::Requested, 2, true});
    CHECK(overlap->second == ConflictVisit{Protection::Requested, 8, false});
}

TEST_CASE("Empty and isolated participants require no pairwise coordination", "[conflicts]") {
    ReservationTable table;
    CHECK(conflicts::detect(table, 0ms, {}) == ConflictGraph{});
    table.robots["C"].unbounded = false;
    table.robots["A"].unbounded = false;
    const auto graph = conflicts::detect(table, 0ms, {});
    CHECK(graph.links.empty());
    CHECK(graph.groups == Groups{{"A"}, {"C"}});
}

TEST_CASE("A shared logical resource carries both visits and the exact overlap", "[conflicts]") {
    Pair pair;
    ResourceUse resource;
    SECTION("different approaches to one station") { resource = StationUse{"dock"}; }
    SECTION("one crossing polygon") { resource = ConflictZoneUse{"X"}; }
    SECTION("one node") { resource = NodeUse{"A"}; }
    SECTION("one physical lane") { resource = LaneUse{42}; }
    pair.a.space.resources = pair.b.space.resources = {resource};
    const auto event = pair.single_event();
    CHECK(event.kind == ConflictKind::SharedResource);
    CHECK(event.first == ConflictVisit{Protection::Forecast, 1, std::holds_alternative<LaneUse>(resource)});
    CHECK(event.second->visit == 5);
    CHECK(event.resource == resource);
    CHECK(event.overlap == TimeWindow{3s, 4s});
    CHECK_FALSE(event.delayed_until);
}

TEST_CASE("A section distinguishes following, opposing directions and exclusion", "[conflicts]") {
    Pair pair;
    pair.a.space.resources = {SectionUse{7, true, false}};
    SECTION("no effect across two independent corridors") {
        pair.b.space.resources = {SectionUse{8, true, false}};
        CHECK(pair.graph().links.empty());
    }
    SECTION("same direction is a dependency but not a physical blocker") {
        pair.b.space.resources = {SectionUse{7, true, false}};
        CHECK(pair.single_event().kind == ConflictKind::Following);
        CHECK_FALSE(reservations::intersects(pair.a.space, pair.b.space));
    }
    SECTION("opposite flow") {
        pair.b.space.resources = {SectionUse{7, false, false}};
        CHECK(pair.single_event().kind == ConflictKind::Opposing);
        CHECK(reservations::intersects(pair.a.space, pair.b.space));
    }
    SECTION("exclusive overrides direction") {
        pair.b.space.resources = {SectionUse{7, true, true}};
        CHECK(pair.single_event().kind == ConflictKind::Exclusive);
        CHECK(reservations::intersects(pair.a.space, pair.b.space));
    }
}

TEST_CASE("Following never hides physical overlap or a shared lane", "[conflicts]") {
    Pair pair;
    pair.b.space = location(0.8);
    pair.a.space.resources = pair.b.space.resources = {SectionUse{0, true, false}};
    SECTION("bodies touch") { CHECK(contains_kind(pair.graph(), ConflictKind::Geometry)); }
    SECTION("shared lane") {
        pair.a.space.resources.emplace_back(LaneUse{8});
        pair.b.space.resources.emplace_back(LaneUse{8});
        CHECK(contains_kind(pair.graph(), ConflictKind::SharedResource));
    }
    CHECK(contains_kind(pair.graph(), ConflictKind::Following));
    CHECK(reservations::intersects(pair.a.space, pair.b.space));
}

TEST_CASE("Coupling forecasts requires both space and time", "[conflicts]") {
    Pair pair;
    pair.b.space = location(0);
    SECTION("adjacent") { pair.b.interval = TimeWindow{4s, 6s}; }
    SECTION("earlier") { pair.b.interval = TimeWindow{0ms, 1s}; }
    SECTION("distant") { pair.b.interval = TimeWindow{1h}; }
    SECTION("spatially separated") { pair.b.space = location(0.81); }
    CHECK(pair.graph().links.empty());
}

TEST_CASE("Unknown entry and open end never create an artificial release time", "[conflicts]") {
    Pair pair;
    pair.b.space = location(0);
    pair.b.interval = TimeWindow{1h};
    SECTION("unknown entry") {
        pair.a.interval.reset();
        CHECK_FALSE(pair.single_event().overlap);
    }
    SECTION("unbounded overlap") {
        pair.a.interval = TimeWindow{2s};
        CHECK(pair.single_event().overlap == TimeWindow{1h});
    }
    SECTION("known exit") {
        pair.a.interval = TimeWindow{2s};
        pair.b.interval->end = 2h;
        CHECK(pair.single_event().overlap == TimeWindow{1h, 2h});
    }
}

TEST_CASE("A link retains two distinct encounters without duplicating participants", "[conflicts]") {
    Pair pair;
    pair.b.space = location(0);
    pair.graph();
    pair.table.robots.at("A").planned.push_back({location(0, 0, 3), TimeWindow{5s, 7s}});
    const auto graph = conflicts::detect(pair.table, 0ms, {});
    CHECK(graph.groups == Groups{{"A", "B"}});
    REQUIRE(graph.links.size() == 1);
    const auto& events = graph.links.front().events;
    REQUIRE(events.size() == 2);
    CHECK(events.front().first->visit == 1);
    CHECK(events.back().first->visit == 3);
    CHECK(events.back().overlap == TimeWindow{5s, 6s});
}

TEST_CASE("Unknown bounds affect all robots and preserve known spatial evidence", "[conflicts]") {
    Pair pair;
    pair.b.space = location(0);
    pair.graph();
    pair.table.robots["C"].unbounded = false;
    pair.table.robots["A"].unbounded = true;
    const auto graph = conflicts::detect(pair.table, 0ms, {});
    CHECK(graph.groups == Groups{{"A", "B", "C"}});
    REQUIRE(graph.links.size() == 2);
    CHECK(contains_kind(graph, ConflictKind::UnknownPosition));
    CHECK(contains_kind(graph, ConflictKind::Geometry));
    CHECK_FALSE(link_between(graph, "B", "C"));
    CHECK(graph.links.front().events.front().first->protection == Protection::Unknown);
    CHECK_FALSE(graph.links.front().events.front().second);
}

TEST_CASE("A loaded tail spanning several lanes reports the common direction once", "[conflicts]") {
    Pair pair;
    const SectionUse section{3, true, false};
    pair.a.space.resources = {LaneUse{4}, section, LaneUse{5}, section};
    pair.b.space.resources = {LaneUse{1}, section, LaneUse{2}, section};
    CHECK(pair.single_event().kind == ConflictKind::Following);
}

TEST_CASE("One robot never competes with itself even across route alternatives", "[conflicts]") {
    Pair pair;
    pair.graph();
    const auto& planned = pair.table.robots.at("A").planned;
    const conflicts::Alternative alternatives[]{{"A", planned}, {"A", planned}};
    CHECK(conflicts::detect(pair.table, 0ms, {}, alternatives).links.empty());
}

TEST_CASE("Conflicting alternatives connect two robots even when their initial routes are disjoint", "[conflicts]") {
    Pair pair;
    const auto base = pair.graph();
    const PlannedReservation a{location(10), TimeWindow{2s, 4s}};
    const PlannedReservation b{location(10), TimeWindow{1s, 5s}};
    const conflicts::Alternative alternatives[]{{"A", {&a, 1}}, {"B", {&b, 1}}};
    const auto graph = conflicts::detect(pair.table, 0ms, {}, alternatives);
    CHECK(graph.groups == Groups{{"A", "B"}});
    REQUIRE(graph.links.size() == 1);
    const auto& event = graph.links.front().events.at(0);
    CHECK(event.first->protection == Protection::Requested);
    CHECK(event.second->protection == Protection::Requested);
    CHECK(event.overlap == TimeWindow{2s, 4s});
    CHECK(conflicts::detect(pair.table, 0ms, {}) == base);
}

TEST_CASE("Delayed entry distinguishes a binding release from adjacent time windows", "[conflicts]") {
    Pair pair;
    pair.graph();
    PlannedReservation trial{location(0), TimeWindow{4s, 5s}};
    const conflicts::Alternative alternative{"B", {&trial, 1}};
    const auto graph = [&] { return conflicts::detect(pair.table, 0ms, {}, {&alternative, 1}); };
    CHECK(graph().links.empty());
    trial.delayed_entry = true;
    const auto event = graph().links.at(0).events.at(0);
    CHECK(event.delayed_until == 4s);
    CHECK_FALSE(event.overlap);
    trial.interval->begin = 4001ms;
    CHECK(graph().links.empty());
}

TEST_CASE("External dependencies preserve every source of protection", "[conflicts][groups]") {
    Pair pair;
    pair.graph();
    auto& other = pair.table.robots.at("A");
    const std::string members[]{"B"};
    std::vector<RequiredExit> exits;
    PlannedReservation trial{location(10), TimeWindow{4s, 5s}};
    const PlannedReservation solved{location(10), TimeWindow{3s, 4s}};
    std::vector<conflicts::Alternative> alternatives{{"B", {&trial, 1}}};
    std::optional<std::string> expected = "A";

    SECTION("unknown position") { other.unbounded = true; }
    SECTION("unknown position of the replanned robot") { pair.table.robots.at("B").unbounded = true; }
    SECTION("pending right") { other.committed.push_back({location(10), "pending"}); }
    SECTION("occupied position") { other.occupancy.emplace(location(10), 1s, true); }
    SECTION("required exit") { exits.push_back({"A", 3, location(10).area}); }
    SECTION("shared direction") {
        other.planned.front().interval = TimeWindow{4s, 5s};
        other.planned.front().space.resources = trial.space.resources = {SectionUse{7, true, false}};
    }
    SECTION("a previously solved neighbour releases the crossing") {
        alternatives.push_back({"A", {&solved, 1}});
        SECTION("independent arrival at the boundary") { expected.reset(); }
        SECTION("waiting for that release") { trial.delayed_entry = true; }
    }
    const auto graph = conflicts::detect(pair.table, 1s, exits, alternatives);
    CHECK(graph.links.empty() == !expected.has_value());
    CHECK(conflicts::first_external_dependency(pair.table, 1s, exits, alternatives, "B", members) == expected);
}

TEST_CASE("A delay elsewhere does not turn a compatible direction into a blocker", "[conflicts]") {
    Pair pair;
    pair.a.space.resources = {SectionUse{1, true, false}};
    pair.graph();
    PlannedReservation trial{location(10), TimeWindow{4s, 5s}, true};
    trial.space.resources = pair.a.space.resources;
    const conflicts::Alternative alternative{"B", {&trial, 1}};
    CHECK(conflicts::detect(pair.table, 0ms, {}, {&alternative, 1}).links.empty());
}

} // namespace
} // namespace traffic_planning_core::test
