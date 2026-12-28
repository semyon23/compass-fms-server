#include "../support/ReservationFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A snapshot separates the observed pose issued prefix and nominal schedule", "[reservations]") {
    ReservationFixture fleet;
    const auto records = fleet.records();
    REQUIRE(records.occupancy);
    CHECK(records.occupancy->confirmed);
    CHECK_FALSE(records.unbounded);
    CHECK(records.route->execution == fleet.execution().id);
    CHECK(records.route->edges == std::vector<std::string>{"ab"});
    REQUIRE(records.committed.size() == 3);
    CHECK(uses(records.committed.front().space, NodeUse{"A"}));
    CHECK(uses(records.committed[1].space, LaneUse{fleet.environment.network().edges.at("ab").lane}));
    CHECK(uses(records.committed.back().space, NodeUse{"B"}));
    REQUIRE(records.planned.size() == 7);
    CHECK(records.planned.at(1).interval == TimeWindow{4s, 9s});
    CHECK(records.planned.at(3).interval == TimeWindow{9s, 15s});
    CHECK(records.planned.at(5).interval == TimeWindow{15s, 19s});
    CHECK(records.planned.at(6).interval == TimeWindow{19s});
    CHECK_FALSE(fleet.table().blocker("R2", location(12)));
    CHECK(fleet.table().forecasts("R2", location(12), {30s}).size() == 1);
    CHECK(fleet.state.reservations.robots.empty());
}

TEST_CASE("Only accepted feedback replaces a forecast and duplicate feedback has no effect", "[reservations]") {
    ReservationFixture fleet;
    const auto result = fleet.plan().value();
    const auto ignored = fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Discarded});
    REQUIRE(ignored);
    CHECK(ignored->reservations.robots.empty());
    fleet.accept();
    CHECK(fleet.state.reservations == result.reservations);
    CHECK(fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Applied})->reservations ==
          result.reservations);
    fleet.advance(7s);
    fleet.on_edge(0, {1, 0});
    const auto updated = fleet.records();
    CHECK(updated.planned.front().interval == TimeWindow{7s, 11s});
    CHECK(fleet.state.reservations.robots.at("R1").planned[1].interval == TimeWindow{4s, 9s});
    fleet.accept();
    CHECK(fleet.state.reservations.robots.at("R1") == updated);
}

TEST_CASE("Operations occupy a visit and an unknown exit does not become an instant departure", "[reservations]") {
    ReservationFixture fleet;
    fleet.execution().operations = {{"work", 1, 3s}};
    CHECK(fleet.records().planned.at(2).interval == TimeWindow{9s, 12s});
    CHECK(fleet.records().planned.at(3).interval == TimeWindow{12s, 18s});
    fleet.execution().operations.front().duration.reset();
    const auto plan = fleet.records().planned;
    CHECK(plan.at(2).interval == TimeWindow{9s});
    CHECK_FALSE(plan.at(3).interval);
    CHECK(fleet.table().blocker("R2", location(5)));
}

TEST_CASE("Loss of contact preserves the last footprint and every issued right", "[reservations]") {
    ReservationFixture fleet(timed_path(), 2);
    fleet.on_edge(0, {2, 0});
    fleet.accept();
    const auto before = fleet.state.reservations.robots.at("R1");
    SECTION("late duplicate") { fleet.snapshot.now = 40s; fleet.sample().observed_at = 40s; }
    SECTION("offline") { fleet.sample().connected = false; }
    SECTION("wrong order") { fleet.sample().execution.order_id = "late"; }
    SECTION("lost localization") { fleet.sample().localized = false; }
    SECTION("old sequence") { --fleet.sample().sequence; }
    SECTION("no observation") { fleet.execution().observation.reset(); }
    SECTION("missing participant") { fleet.snapshot.executions.clear(); fleet.snapshot.robots.clear(); }
    SECTION("mission disappeared") { fleet.snapshot.executions.clear(); }
    const auto after = fleet.records();
    REQUIRE(after.occupancy);
    CHECK_FALSE(after.occupancy->confirmed);
    CHECK_FALSE(after.unbounded);
    CHECK(after.occupancy->space == before.occupancy->space);
    CHECK(after.committed == before.committed);
    CHECK(after.planned.empty());
    CHECK(fleet.table().blocker("R2", location(8)));
    fleet.accept();
    CHECK(fleet.state.reservations.robots.at("R1").committed == before.committed);
}

TEST_CASE("Unconfirmed extension protects only the potential extra prefix", "[reservations]") {
    ReservationFixture fleet;
    fleet.execution().pending_extension = PendingExtension{"send-1", 2};
    const auto report = fleet.assess();
    CHECK(report.furthest_stop == 1);
    CHECK(report.visits[2].stop == StopReason::PendingCommand);
    const auto table = fleet.table();
    CHECK(table.blocker("R2", location(5))->protection == Protection::Committed);
    CHECK(table.blocker("R2", location(8))->protection == Protection::Pending);
    CHECK_FALSE(table.blocker("R2", location(12)));
    fleet.accept();
    fleet.execution().pending_extension.reset();
    fleet.snapshot.now += 20s;
    CHECK(fleet.table().blocker("R2", location(8))->protection == Protection::Pending);
    fleet.accept();
    fleet.advance(30s);
    CHECK(fleet.table().blocker("R2", location(8))->protection == Protection::Pending);
    CHECK(fleet.assess().furthest_stop == 1);
}

TEST_CASE("Only a matching confirmed refusal removes an unexecuted extension", "[reservations]") {
    ReservationFixture fleet;
    fleet.execution().pending_extension = PendingExtension{"cmd", 2};
    fleet.accept();
    fleet.execution().pending_extension.reset();
    fleet.execution().rejected_extension_id = "cmd";
    SECTION("wrong ID") {
        fleet.execution().rejected_extension_id = "other";
        CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
        return;
    }
    SECTION("another revision") {
        ++fleet.execution().id.revision;
        fleet.sample().execution = fleet.execution().id;
        CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
        return;
    }
    SECTION("offline after the refusal") { fleet.sample().connected = false; }
    SECTION("fresh pose") {}
    CHECK_FALSE(fleet.table().blocker("R2", location(8)));
    CHECK(fleet.table().blocker("R2", location(5)));
    CHECK(fleet.table().blocker("R2", location(0)));
    fleet.accept();
    CHECK(fleet.records() == fleet.state.reservations.robots.at("R1"));
}

TEST_CASE("Acknowledging an extension does not move the robot or clear its previous path", "[reservations]") {
    ReservationFixture fleet;
    fleet.execution().pending_extension = PendingExtension{"cmd", 2};
    fleet.accept();
    fleet.execution().pending_extension.reset();
    fleet.execution().base_end = 2;
    const auto table = fleet.table();
    CHECK(table.blocker("R2", location(8))->protection == Protection::Committed);
    CHECK(table.blocker("R2", location(0))->protection == Protection::Occupied);
    CHECK(table.blocker("R2", location(2))->protection == Protection::Committed);
    CHECK_FALSE(table.robots.at("R1").route->pending);
}

TEST_CASE("A legacy pending flag without an extent conservatively protects the entire suffix", "[reservations]") {
    ReservationFixture fleet;
    fleet.execution().command_pending = true;
    CHECK(fleet.table().blocker("R2", location(12))->protection == Protection::Pending);
    fleet.accept();
    fleet.execution().command_pending = false;
    CHECK(fleet.table().blocker("R2", location(12)));
}

TEST_CASE("A revision cannot shorten or replace the issued prefix", "[reservations]") {
    auto map = timed_path();
    map.edges.push_back({"bd", "B", "D"});
    ReservationFixture fleet(map, 2);
    fleet.execution().edges.pop_back();
    fleet.accept();
    ++fleet.sample().sequence;
    ++fleet.execution().id.revision;
    fleet.sample().execution = fleet.execution().id;
    SECTION("shorten") { fleet.execution().base_end = 1; }
    SECTION("replace") { fleet.execution().edges = {"ab", "bd"}; }
    SECTION("change step without reconciliation") {
        fleet.execution().id.step_id = "other";
        fleet.sample().execution = fleet.execution().id;
    }
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    CHECK(fleet.state.reservations.blocker("R2", location(8)));
}

TEST_CASE("Changing the unissued suffix replaces only its forecasts", "[reservations]") {
    auto map = timed_path();
    map.nodes.push_back({"X", {5, 6}});
    map.edges.push_back({"bx", "B", "X"});
    ReservationFixture fleet(map);
    fleet.execution().edges.pop_back();
    fleet.accept();
    const auto before = fleet.state.reservations.robots.at("R1");
    fleet.execution().edges = {"ab", "bx"};
    ++fleet.execution().id.revision;
    fleet.sample().execution = fleet.execution().id;
    ++fleet.sample().sequence;
    const auto after = fleet.records();
    CHECK(before.committed == after.committed);
    CHECK(uses(after.planned.back().space, NodeUse{"X"}));
    CHECK(fleet.table().forecasts("R2", location(12), {4s}).empty());
}

TEST_CASE("Losing state with no trustworthy pose cannot produce a free map", "[reservations]") {
    ReservationFixture fleet;
    fleet.sample().localized = false;
    const auto table = fleet.table();
    CHECK(table.robots.at("R1").unbounded);
    CHECK(table.blocker("R2", location(80))->protection == Protection::Unknown);
    fleet.accept();
    fleet.advance(5s);
    fleet.sample().localized = true;
    CHECK_FALSE(fleet.records().unbounded);
    CHECK_FALSE(fleet.table().blocker("R2", location(80)));
}

TEST_CASE("An unobserved extension beyond the known geometry requires reconciliation", "[reservations]") {
    ReservationFixture fleet;
    fleet.accept();
    fleet.execution().base_end = 2;
    fleet.sample().connected = false;
    CHECK(fleet.records().unbounded);
    CHECK(fleet.table().blocker("R2", location(8)));
}

TEST_CASE("Retiring a mission needs explicit proof and leaves the parked footprint in place", "[reservations]") {
    ReservationFixture fleet;
    fleet.at_node(1);
    fleet.accept();
    const auto id = fleet.execution().id;
    fleet.snapshot.executions.clear();
    fleet.robot().stationary = StationaryObservation{100, 4s, 500ms, {5, 0}};
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    fleet.snapshot.retired.push_back(id);
    const auto records = fleet.records();
    CHECK_FALSE(records.route);
    CHECK(records.committed.empty());
    CHECK(records.planned.empty());
    CHECK(fleet.table().blocker("R2", location(5))->protection == Protection::Occupied);
    fleet.accept();
    fleet.snapshot.now = 25s;
    fleet.robot().stationary->observed_at = 25s;
    CHECK_FALSE(fleet.records().occupancy->confirmed);
    CHECK(fleet.table().blocker("R2", location(5)));
}

TEST_CASE("Missing facts cannot be replaced by a bare retirement notice", "[reservations]") {
    ReservationFixture fleet;
    fleet.accept();
    fleet.snapshot.retired.push_back(fleet.execution().id);
    fleet.snapshot.executions.clear();
    CHECK(fleet.table().blocker("R2", location(5)));
    CHECK(fleet.table().blocker("R2", location(0)));
}

TEST_CASE("A repeated parking report cannot change the confirmed robot or load footprint", "[reservations]") {
    ReservationFixture fleet;
    fleet.add_idle("R2", "D", {12, 0});
    fleet.snapshot.conflict_zones["bay"] = rectangle(11, -1, 13, 1);
    fleet.accept();
    const auto& original = fleet.state.reservations.robots.at("R2");
    CHECK(fleet.table().robots.at("R2") == original);
    auto& parked = fleet.snapshot.robots.back();
    SECTION("other node") { parked.node_id = "B"; }
    SECTION("other load") { parked.geometry = loaded_robot(); }
    SECTION("other position") { parked.stationary->position = {11, 0}; }
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidReservation));
}

TEST_CASE("Stale parked and missing robots keep the observed area until a new fact arrives", "[reservations]") {
    ReservationFixture fleet;
    fleet.add_idle("R2", "D", {12, 0});
    fleet.accept();
    auto& parked = fleet.snapshot.robots.back();
    fleet.advance(6s);
    parked.stationary->observed_at = 6s;
    CHECK(fleet.assess().furthest_stop == 2);
    CHECK_FALSE(fleet.table().robots.at("R2").occupancy->confirmed);
    parked.stationary->sequence++;
    parked.stationary->position = {8, 0};
    parked.node_id = "C";
    CHECK(fleet.assess().furthest_stop == 1);
    CHECK_FALSE(fleet.table().blocker("R3", location(12)));
}

TEST_CASE("A second extension cannot overwrite one whose outcome is unknown", "[reservations]") {
    ReservationFixture fleet;
    fleet.execution().pending_extension = PendingExtension{"cmd-1", 2};
    fleet.accept();
    fleet.execution().pending_extension = PendingExtension{"cmd-2", 3};
    CHECK(fleet.plan() == std::unexpected(PlanningError::UnreconciledExecution));
    CHECK(fleet.state.reservations.blocker("R2", location(8))->protection == Protection::Pending);
}

TEST_CASE("Ill-formed resource facts do not enter the table", "[reservations]") {
    ReservationFixture fleet;
    SECTION("extension past goal") { fleet.execution().pending_extension = PendingExtension{"x", 4}; }
    SECTION("extension inside base") { fleet.execution().pending_extension = PendingExtension{"x", 1}; }
    SECTION("empty command ID") { fleet.execution().pending_extension = PendingExtension{"", 2}; }
    SECTION("station missing") { fleet.execution().station_visits = {{1, "wrong"}}; }
    SECTION("invalid conflict polygon") { fleet.snapshot.conflict_zones["Z"] = {{0, 0}, {1, 0}}; }
    SECTION("simultaneous stationary and executing") {
        fleet.robot().stationary = StationaryObservation{1, 4s, 1s, {0, 0}};
    }
    CHECK(fleet.plan() == std::unexpected(PlanningError::InvalidReservation));
}

} // namespace
} // namespace traffic_planning_core::test
