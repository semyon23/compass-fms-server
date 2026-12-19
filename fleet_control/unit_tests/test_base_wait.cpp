#include "missions/BaseWait.hpp"
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <vector>

namespace {
using namespace traffic;
using namespace std::chrono_literals;

struct Record {
    BaseWait::Cause next;
    BaseWait::Time::duration previous, total;
    bool requested;
};

struct Trace {
    BaseWait log;
    std::vector<Record> rows;
    fms::v1::MoveProgress move;
    GrantWait::Position at{1, 2, 0};

    Trace() {
        move.set_last_node_id("A");
        move.set_total_nodes(4);
        move.set_released_nodes(1);
        move.set_waiting_for_release(true);
    }
    void operator()(const BaseWait::Stop& s, const BaseWait::Cause& next, BaseWait::Time now) {
        rows.push_back({next, now - s.since, now - s.start, s.requested});
    }
    void state(std::chrono::milliseconds t) { log.observe(at, move, BaseWait::Time{} + t, *this); }
    void flush(std::chrono::milliseconds t) { log.publish(BaseWait::Time{} + t, *this); }
};
}

TEST_CASE("One base stop survives peer changes and ends on the robot confirmation", "[base-wait]") {
    Trace t;
    // Ранний запрос в движении не начинает отсчёт.
    t.move.set_base_requested(true);
    t.move.set_waiting_for_release(false);
    t.state(0ms);
    CHECK(t.rows.empty());
    t.move.set_waiting_for_release(true);
    t.state(100ms);
    t.log.note("queue", "B");
    t.flush(110ms);
    t.state(200ms);
    t.log.note("queue", "B");
    t.flush(220ms);
    REQUIRE(t.rows.size() == 2);
    t.log.note("queue", "C");
    t.flush(240ms);
    CHECK(t.rows.back().previous == 130ms);

    // Дальний резерв не объясняет отказ в ближней остановке.
    t.log.note("reserved", "D", "X");
    t.log.note("exit", "C", "P", "Q");
    t.flush(300ms);
    REQUIRE(t.rows.size() == 4);
    CHECK(t.rows.back().next == BaseWait::Cause{"exit", "C", "P", "Q"});
    CHECK(t.rows.back().total == 200ms);
    t.log.note("clear_pending");
    t.log.note("queued");
    t.flush(400ms);
    t.move.set_revision(1);
    t.move.set_released_nodes(3);
    t.move.set_waiting_for_release(false);
    t.state(440ms);
    REQUIRE(t.rows.size() == 6);
    CHECK(t.rows[4].next.code == "queued");
    CHECK(t.rows.back().next.code == "await_state");
    t.move.set_confirmed_revision(1);
    t.state(460ms);
    t.state(480ms);
    REQUIRE(t.rows.size() == 7);
    CHECK(t.rows.back().next.code == "confirmed");
    CHECK(t.rows.back().previous == 20ms);
    CHECK(t.rows.back().total == 360ms);
}

TEST_CASE("A new horizon, retry or rejection cannot report a successful grant", "[base-wait]") {
    Trace t;
    t.state(0ms);
    REQUIRE(t.rows.size() == 1);
    CHECK_FALSE(t.rows.back().requested);
    t.log.note("queued");
    t.flush(5ms);
    t.move.set_revision(1);
    t.move.set_confirmed_revision(1);
    t.state(10ms); // Изменился только horizon.
    REQUIRE(t.rows.size() == 3);
    CHECK(t.rows.back().next.code == "planning");
    CHECK(t.rows.back().total == 10ms);
    t.move.set_revision(0);
    t.move.set_confirmed_revision(0);
    t.state(15ms); // Старый State.
    CHECK(t.rows.size() == 3);
    ++t.at.attempt;
    t.state(20ms);
    REQUIRE(t.rows.size() == 5);
    CHECK(t.rows[3].next.code == "interrupted");
    CHECK(t.rows.back().total == 0ms);
    t.move.set_update_rejected("rejected");
    t.state(30ms);
    t.log.note("queue", "B");
    t.flush(40ms);
    REQUIRE(t.rows.size() == 6);
    CHECK(t.rows.back().next.code == "rejected");
    CHECK(t.rows.back().total == 10ms);
}

TEST_CASE("The gate distinguishes a parked robot from its future reservation", "[base-wait]") {
    Trace t;
    t.state(0ms);
    Graph g;
    g.map_id = "map";
    g.version = 1;
    g.nodes = {{"A"}, {"X"}, {"B"}};
    for (unsigned i = 0; i < g.nodes.size(); ++i) g.node_index[g.nodes[i].id] = i;
    g.edges = {{"AX", 0, 1, 1}, {"BX", 2, 1, 1}};
    const ProtectedRoute path{"a", "m/s1", "map", 1, {0, 1}, {0}};
    std::vector<ProtectedRoute> held{{"a", "m/s1", "map", 1, {0}, {}}};
    std::vector<TrafficOccupant> robots{{"a", "map", "A", true, true}, {"b", "map", "X", true}};
    std::string expected = "occupied";
    SECTION("B stands on X") {}
    SECTION("B has permission to move to X") {
        robots[1] = {"b", "map", "B", true, true};
        held.push_back({"b", "peer/s0", "map", 1, {2, 1}, {1}});
        expected = "reserved";
    }
    const auto gate = FixedRouteGate{}.plan_extension(g, robots, held, path, [](auto) { return true; });
    REQUIRE_FALSE(gate.granted);
    t.log.denied(gate, g, path, &robots[1]);
    t.flush(1ms);
    REQUIRE(t.rows.size() == 2);
    CHECK(t.rows.back().next == BaseWait::Cause{expected, "b", "X", ""});
}

TEST_CASE("A stop after dispatch accepted an extension needs a known old boundary", "[base-wait]") {
    Trace t;
    t.move.set_waiting_for_release(false);
    t.move.set_released_nodes(2);
    t.state(0ms);
    t.move.set_waiting_for_release(true);
    t.move.set_revision(1);
    t.move.set_released_nodes(3);
    t.state(10ms); // До прежнего конца ещё есть ребро.
    CHECK(t.rows.empty());
    t.at.node_index = 1;
    t.move.set_last_node_index(1);
    t.move.set_last_node_id("X");
    t.state(20ms);
    REQUIRE(t.rows.size() == 1);
    CHECK(t.rows.back().next.code == "await_state");
    t.move.set_confirmed_revision(1);
    t.move.set_waiting_for_release(false);
    t.state(50ms);
    REQUIRE(t.rows.size() == 2);
    CHECK(t.rows.back().next.code == "confirmed");
    CHECK(t.rows.back().total == 30ms);
}
