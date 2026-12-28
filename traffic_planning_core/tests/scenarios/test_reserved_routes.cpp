#include "../support/ReservationFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

NetworkDefinition corridor() {
    return {.nodes = {{"A", {0, 0}}, {"B", {3, 0}}, {"C", {6, 0}}, {"D", {9, 0}},
                      {"E", {12, 0}}, {"F", {15, 0}}, {"G", {18, 0}}},
            .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"}, {"de", "D", "E"},
                      {"ef", "E", "F"}, {"fg", "F", "G"}, {"gf", "G", "F"}, {"ba", "B", "A"}}};
}

ReservationFixture convoy() {
    ReservationFixture fleet(corridor());
    fleet.set_path("R1", "E", {"ef", "fg"}, 2);
    fleet.set_path("R2", "C", {"cd", "de"}, 1);
    fleet.set_path("R3", "A", {"ab", "bc"}, 1);
    return fleet;
}

NetworkDefinition crossing() {
    return {.nodes = {{"W", {-3, 0}}, {"E", {3, 0}}, {"S", {0, -3}}, {"N", {0, 3}}},
            .edges = {{"we", "W", "E"}, {"sn", "S", "N"}}};
}

TEST_CASE("A loaded tail holds both the previous node and physical lane until it clears", "[reservations]") {
    ReservationFixture fleet(timed_path(), 2);
    fleet.robot().geometry = loaded_robot();
    const auto ab = fleet.environment.network().edges.at("ab").lane;
    fleet.on_edge(1, {5.6, 0}, 0.4);
    fleet.snapshot.conflict_zones["crossing"] = rectangle(4.5, -0.3, 5, 0.3);
    const auto before = fleet.records();
    CHECK(uses(before.occupancy->space, NodeUse{"B"}));
    CHECK(uses(before.occupancy->space, LaneUse{ab}));
    CHECK(uses(before.occupancy->space, ConflictZoneUse{"crossing"}));
    fleet.accept();
    fleet.advance(5s);
    fleet.on_edge(1, {5.75, 0}, 0.4);
    CHECK(uses(fleet.records().occupancy->space, NodeUse{"B"}));
    fleet.accept();
    fleet.advance(5100ms);
    fleet.on_edge(1, {5.77, 0}, 0.4);
    const auto cleared = fleet.records();
    CHECK_FALSE(uses(cleared.occupancy->space, NodeUse{"B"}));
    CHECK_FALSE(uses(cleared.occupancy->space, LaneUse{ab}));
    CHECK_FALSE(uses(cleared.occupancy->space, ConflictZoneUse{"crossing"}));
    CHECK(uses(cleared.occupancy->space, LaneUse{fleet.environment.network().edges.at("bc").lane}));
}

TEST_CASE("An old observation cannot release a pallet by changing its profile", "[reservations]") {
    ReservationFixture fleet(timed_path(), 2);
    fleet.robot().geometry = loaded_robot();
    fleet.on_edge(1, {5.6, 0}, 0.4);
    fleet.accept();
    fleet.robot().geometry = empty_robot();
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    CHECK(uses(fleet.state.reservations.robots.at("R1").occupancy->space, NodeUse{"B"}));
}

TEST_CASE("Clearing the first B preserves the distinct issued return to B", "[reservations]") {
    auto map = timed_path();
    map.edges[2] = {"cb", "C", "B"};
    map.edges.push_back({"bd", "B", "D", {{5, 2}, {12, 2}}});
    ReservationFixture fleet(map, 4);
    fleet.accept();
    fleet.advance(12s);
    fleet.at_node(2);
    const auto table = fleet.table();
    const auto& records = table.robots.at("R1");
    CHECK_FALSE(uses(records.occupancy->space, NodeUse{"B"}));
    CHECK(std::ranges::none_of(records.committed, [](const auto& claim) { return claim.space.visit == 1; }));
    CHECK(std::ranges::any_of(records.committed, [](const auto& claim) {
        return claim.space.visit == 3 && uses(claim.space, NodeUse{"B"});
    }));
    CHECK(table.blocker("R2", location(5))->owner_visit == 3);
    fleet.accept();
    fleet.advance(20s);
    fleet.at_node(4);
    CHECK_FALSE(fleet.table().blocker("R2", location(5)));
    CHECK(fleet.table().blocker("R2", location(12))->protection == Protection::Occupied);
}

TEST_CASE("Three robots keep separate stopping positions along a common corridor", "[reservations]") {
    auto fleet = convoy();
    const auto result = fleet.plan().value();
    REQUIRE(result.motion.size() == 3);
    CHECK(result.motion[0].furthest_stop == 2);
    CHECK(result.motion[1].furthest_stop == 1);
    CHECK(result.motion[2].furthest_stop == 1);
    CHECK(result.blockers.at("R2").owner == "R1");
    CHECK(result.blockers.at("R3").owner == "R2");
    for (const auto& report : result.motion) CHECK_FALSE(report.base_needs_review);
    CHECK(result.plans.empty());
    std::ranges::reverse(fleet.snapshot.robots);
    std::ranges::reverse(fleet.snapshot.executions);
    const auto reordered = fleet.plan().value();
    CHECK(reordered.reservations == result.reservations);
    CHECK(reordered.blockers == result.blockers);
    CHECK(reordered.motion.front() == result.motion.back());
}

TEST_CASE("Expiry of a forecast cannot clear E for the follower", "[reservations]") {
    auto fleet = convoy();
    fleet.accept();
    fleet.snapshot.now = 30s;
    for (auto& execution : fleet.snapshot.executions) execution.observation->observed_at = 30s;
    auto& follower = *fleet.snapshot.executions[1].observation;
    ++follower.sequence;
    const auto result = fleet.plan().value();
    CHECK(result.motion.front().issue == MotionIssue::StaleObservation);
    CHECK(result.motion[1].furthest_stop == 1);
    CHECK(result.blockers.at("R2").owner == "R1");
    CHECK_FALSE(result.reservations.robots.at("R1").occupancy->confirmed);
}

TEST_CASE("Early and delayed departure reopen only what the leader actually cleared", "[reservations]") {
    auto fleet = convoy();
    fleet.robot().geometry = loaded_robot();
    fleet.accept();
    SECTION("early") { fleet.advance(5s); }
    SECTION("delayed") { fleet.advance(15s); }
    for (std::size_t i = 1; i < 3; ++i) {
        auto& sample = *fleet.snapshot.executions[i].observation;
        ++sample.sequence;
        sample.observed_at = fleet.snapshot.now;
    }
    fleet.on_edge(0, {12.6, 0});
    CHECK(fleet.plan()->motion[1].furthest_stop == 1);
    fleet.accept();
    fleet.advance(fleet.snapshot.now + 400ms);
    fleet.on_edge(0, {13.3, 0});
    const auto cleared = fleet.plan().value();
    CHECK(cleared.motion[1].furthest_stop == 2);
    CHECK(cleared.motion[2].furthest_stop == 1);
    CHECK_FALSE(cleared.blockers.contains("R2"));
    CHECK(cleared.blockers.at("R3").owner == "R2");
}

TEST_CASE("Loss of the middle robot after a partial update leaves both followers protected", "[reservations]") {
    auto fleet = convoy();
    fleet.on_edge(0, {14, 0});
    fleet.snapshot.executions[1].pending_extension = PendingExtension{"to-E", 2};
    fleet.accept();
    fleet.snapshot.executions[1].observation->connected = false;
    fleet.snapshot.executions[1].pending_extension.reset();
    const auto result = fleet.plan().value();
    const auto& second = result.reservations.robots.at("R2");
    REQUIRE(second.route->pending);
    CHECK(second.route->pending->command_id == "to-E");
    CHECK(result.reservations.blocker("R3", location(12))->protection == Protection::Pending);
    CHECK(result.motion[2].furthest_stop == 1);
    CHECK_FALSE(result.motion[2].base_needs_review);
}

TEST_CASE("Opposite entry is blocked by a distant issued lane of the same section", "[reservations]") {
    ReservationFixture fleet(corridor());
    fleet.set_path("R1", "A", {"ab"}, 1);
    fleet.set_path("R2", "G", {"gf"}, 0);
    auto result = fleet.plan().value();
    CHECK(result.motion[1].furthest_stop == 0);
    CHECK(result.blockers.at("R2").protection == Protection::Committed);
    fleet.execution().base_end = 0;
    result = fleet.plan().value();
    CHECK(result.motion[1].furthest_stop == 1);
    CHECK(result.blockers.empty());
}

TEST_CASE("An exclusive section blocks another entry even in the same direction", "[reservations]") {
    auto map = corridor();
    map.sections = {{"tunnel", {"ab", "bc", "cd", "de", "ef", "fg"}, TrafficMode::Exclusive}};
    ReservationFixture fleet(map);
    fleet.set_path("R1", "E", {"ef", "fg"}, 1);
    fleet.set_path("R2", "A", {"ab"}, 0);
    const auto result = fleet.plan().value();
    CHECK(result.blockers.at("R2").owner == "R1");
    CHECK(result.motion[1].furthest_stop == 0);
}

TEST_CASE("Issued crossing paths interact across different node and lane IDs", "[reservations]") {
    ReservationFixture fleet(crossing());
    fleet.set_path("R1", "W", {"we"}, 1);
    fleet.set_path("R2", "S", {"sn"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    const auto result = fleet.plan().value();
    CHECK(result.blockers.at("R2").protection == Protection::Committed);
    CHECK(result.motion[1].furthest_stop == 0);
    CHECK_FALSE(result.motion[1].arrival_at);
    CHECK_FALSE(result.motion[0].base_needs_review);
    fleet.snapshot.executions.back().base_end = 1;
    const auto conflict = fleet.plan().value();
    CHECK(conflict.motion[0].base_needs_review);
    CHECK(conflict.motion[1].base_needs_review);
    CHECK_FALSE(conflict.reservations.robots.at("R2").committed.empty());
}

TEST_CASE("Crossing forecasts alone do not install rights", "[reservations]") {
    ReservationFixture fleet(crossing());
    fleet.set_path("R1", "W", {"we"}, 0);
    fleet.set_path("R2", "S", {"sn"}, 0);
    const auto result = fleet.plan().value();
    const auto& table = result.reservations;
    CHECK(result.blockers.empty());
    const auto& first = table.robots.at("R1").planned.at(1);
    const auto& second = table.robots.at("R2").planned.at(1);
    CHECK_FALSE(table.forecasts("R1", first.space, *first.interval).empty());
    const std::vector<SpaceRequest> pair{{"R1", first.space}, {"R2", second.space}};
    CHECK(table.check_batch(pair)->protection == Protection::Requested);
    CHECK(result.plans.empty());
}

TEST_CASE("A turn with a pallet reserves its intermediate sweep", "[reservations]") {
    NetworkDefinition map{.nodes = {{"A", {0.8, 0}}, {"B", {0.8, 3}}}, .edges = {{"ab", "A", "B"}}};
    ReservationFixture fleet(map);
    fleet.snapshot.conflict_zones["turn"] = rectangle(-1, -0.2, 0, 0.2);
    fleet.robot().geometry = loaded_robot();
    const auto records = fleet.records();
    CHECK_FALSE(uses(records.occupancy->space, ConflictZoneUse{"turn"}));
    CHECK(uses(records.committed.at(1).space, ConflictZoneUse{"turn"}));
    CHECK_FALSE(uses(records.committed.back().space, ConflictZoneUse{"turn"}));
}

TEST_CASE("A parked robot can obstruct a lane without having a mission", "[reservations]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {6.5, 0.65}});
    ReservationFixture fleet(map);
    fleet.add_idle("R2", "P", {6.5, 0.65});
    CHECK(fleet.assess().furthest_stop == 3);
    fleet.snapshot.robots.back().geometry = loaded_robot();
    ++fleet.snapshot.robots.back().stationary->sequence;
    const auto result = fleet.plan().value();
    CHECK(result.motion.front().furthest_stop == 1);
    CHECK(result.blockers.at("R1").owner == "R2");
    CHECK(result.blockers.at("R1").protection == Protection::Occupied);
    CHECK(result.reservations.robots.at("R2").committed.empty());
}

TEST_CASE("Two approaches to an occupied station share the operation resource", "[reservations]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {12, 5}});
    map.stations.push_back({"dock", StationKind::Loading, {12, 3}, {"D", "P"}});
    ReservationFixture fleet(map);
    fleet.add_idle("R2", "P", {12, 5});
    fleet.snapshot.robots.back().stationary->station_id = "dock";
    fleet.execution().station_visits[3] = "dock";
    CHECK(fleet.assess().furthest_stop == 2);
    fleet.execution().station_visits = {{1, "dock"}};
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidReservation));
}

TEST_CASE("Updated conflict zones also cover remembered positions of disconnected robots", "[reservations]") {
    auto map = timed_path();
    map.nodes.push_back({"P", {12, 5}});
    ReservationFixture fleet(map);
    fleet.add_idle("R2", "P", {12, 5});
    fleet.accept();
    fleet.snapshot.robots.pop_back();
    fleet.snapshot.conflict_zones["shared"] = rectangle(11.9, -0.1, 12.1, 5.2);
    CHECK(fleet.assess().furthest_stop == 2);
    CHECK(fleet.plan()->blockers.at("R1").owner == "R2");
}

} // namespace
} // namespace traffic_planning_core::test
