#include "missions/PassReservations.hpp"
#include "missions/BaseManager.hpp"
#include "traffic/TrafficSnapshot.hpp"

#include "fms_types.pb.h"
#include <catch2/catch_test_macros.hpp>
#include <google/protobuf/util/time_util.h>

#include <limits>
#include <stdexcept>
#include <utility>

namespace {

using namespace traffic;
namespace msg = fms::v1;

msg::RobotStatus ready_at(std::int64_t time) {
    msg::RobotStatus status;
    status.set_connection(msg::CONNECTION_STATE_ONLINE);
    status.mutable_observed_order()->set_idle(true);
    status.mutable_safety()->set_emergency_stop(msg::EMERGENCY_STOP_NONE);
    *status.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(time);
    return status;
}

msg::MoveProgress at_boundary() {
    msg::MoveProgress p;
    p.set_total_nodes(4);
    p.set_released_nodes(2);
    p.set_last_node_index(1);
    p.set_revision(3);
    p.set_confirmed_revision(3);
    p.set_waiting_for_release(true);
    return p;
}

TEST_CASE("A usable state must be current and safe at the time of the pass", "[traffic-snapshot]") {
    constexpr std::int64_t at = 100'123;
    auto s = ready_at(at);
    const auto read = [&](std::int64_t now) { return TrafficSnapshot::usable_at(&s, now); };
    CHECK_FALSE(TrafficSnapshot::usable_at(nullptr, at));
    CHECK(read(at) == at);
    CHECK_FALSE(read(at - 1));
    CHECK(read(at + DetourTiming::state_interval) == at);
    CHECK_FALSE(read(at + DetourTiming::state_interval + 1));
    s.add_errors()->set_level(msg::ERROR_LEVEL_WARNING);
    CHECK(read(at) == at);

    SECTION("missing sample") { s.clear_last_state_at(); }
    SECTION("empty timestamp") { s.mutable_last_state_at()->Clear(); }
    SECTION("paused") { s.set_paused(true); }
    SECTION("field violation") { s.mutable_safety()->set_field_violation(true); }
    SECTION("emergency stop") { s.mutable_safety()->set_emergency_stop(msg::EMERGENCY_STOP_REMOTE); }
    SECTION("critical error") { s.add_errors()->set_level(msg::ERROR_LEVEL_CRITICAL); }
    SECTION("fatal error") { s.add_errors()->set_level(msg::ERROR_LEVEL_FATAL); }
    CHECK_FALSE(read(at));
}

TEST_CASE("Robot state is sampled once per pass and cannot release an occupied path", "[traffic-snapshot]") {
    const std::vector<TrafficOccupant> fleet{{"C", "m", "Y"}, {"A", "m", "X"}, {"B", "m", "Z"}};
    const TrafficSnapshot::Bases bases{{"C", {"C", "job/s0", "m", 1, {0, 1}, {0}}}};
    auto ready = ready_at(123'000);
    auto paused = ready;
    paused.set_paused(true);
    std::map<std::string, unsigned> count;
    const auto live = [&](const std::string& id) -> const msg::RobotStatus* {
        ++count[id];
        if (id == "C") return nullptr; // Потеря связи сохраняет весь резерв.
        return id == "A" ? &ready : &paused;
    };
    const TrafficSnapshot pass(123'100, fleet, bases, live);
    ready.set_paused(true);
    paused.set_paused(false);
    CHECK(pass.healthy("A"));
    CHECK(pass.state_time("A") == 123'000);
    CHECK_FALSE(pass.healthy("B"));
    CHECK_FALSE(pass.healthy("C"));
    CHECK_FALSE(pass.healthy("missing"));
    CHECK(pass.occupants() == fleet);
    CHECK(pass.base("C") == bases.at("C"));
    CHECK(count == std::map<std::string, unsigned>{{"A", 1}, {"B", 1}, {"C", 1}});
    const TrafficSnapshot next(123'101, fleet, bases, live);
    CHECK_FALSE(next.healthy("A"));
    CHECK(next.healthy("B"));
    CHECK(pass.healthy("A"));
}

TEST_CASE("One grant blocks a conflicting approach in the same pass", "[traffic-snapshot]") {
    // Оба робота хотят проехать через X. Изменяем только рабочую копию первого пути.
    Graph g;
    g.map_id = "m";
    g.version = 2;
    g.nodes = {{"L"}, {"R"}, {"X"}, {"P"}, {"Q"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"LX", 0, 2, 1}, {"RX", 1, 2, 1}, {"XP", 2, 3, 1}, {"XQ", 2, 4, 1}};
    const std::vector<TrafficOccupant> fleet{{"B", "m", "R", true, true}, {"A", "m", "L", true, true}};
    const TrafficSnapshot::Bases bases{{"B", {"B", "b/s0", "m", 2, {1}, {}}},
                                       {"A", {"A", "a/s0", "m", 2, {0}, {}}}};
    const     TrafficSnapshot snapshot(100, fleet, bases, [](const auto&) { return nullptr; });
    PassReservations work(snapshot);
    const auto& held = work.held();
    const auto* first_slot = &work.base("A");
    const auto* second_slot = &work.base("B");
    const ProtectedRoute first{"A", "a/s0", "m", 2, {0, 2, 3}, {0, 2}};
    const ProtectedRoute second{"B", "b/s0", "m", 2, {1, 2, 4}, {1, 3}};
    const FixedRouteGate gate;
    REQUIRE(gate.check(g, snapshot.occupants(), held, first).granted);
    REQUIRE(gate.check(g, snapshot.occupants(), held, second).granted);
    BaseManager manager;
    manager.restore_missing(first);
    const auto change = work.record(manager.routes().at(first.robot), 1);
    CHECK(change.before == snapshot.base("A"));
    CHECK(change.after == first);
    CHECK(snapshot.held().front() == bases.at("A"));
    CHECK_FALSE(gate.check(g, snapshot.occupants(), held, second).granted);
    CHECK(&work.base("A") == first_slot);
    CHECK(&work.base("B") == second_slot);
    CHECK(*first_slot == first);
    CHECK(*second_slot == bases.at("B"));
    CHECK(bases.at("A").nodes.size() == 1);
}

TEST_CASE("A reservation cannot change owners or steps within one pass", "[traffic-snapshot]") {
    TrafficSnapshot::Bases bases{{"R", {"R", "order/s0", "m", 2, {0}, {}}}};
    const auto no_state = [](const auto&) { return nullptr; };
    const TrafficSnapshot snapshot(0, {}, bases, no_state);
    PassReservations work(snapshot);
    auto next = snapshot.base("R");
    SECTION("unknown robot") { next.robot = "X"; }
    SECTION("other step") { next.key = "order/s1"; }
    SECTION("other map") { next.map = "m2"; }
    SECTION("other version") { ++next.version; }
    next.nodes.push_back(1);
    next.edges.push_back(0);
    BaseManager manager;
    manager.restore_missing(next);
    CHECK_THROWS_AS(work.record(manager.routes().at(next.robot), 0), std::logic_error);
    CHECK(work.count() == 0);
    CHECK(work.held() == snapshot.held());
    CHECK(snapshot.base("R") == bases.at("R"));
    bases.at("R").robot = "X";
    CHECK_THROWS_AS(TrafficSnapshot(0, {}, bases, no_state), std::logic_error);
}

TEST_CASE("Waiting at the boundary and requesting an extension are distinct", "[traffic-snapshot]") {
    auto p = at_boundary();
    const auto read = [&] { return StepSnapshot::read(p, true, false); };
    REQUIRE(read().waiting);
    REQUIRE(read().can_review);
    CHECK(read().released == 2);
    CHECK(read().opposing_anchor() == 1);
    const auto sending = StepSnapshot::read(p, true, true);
    CHECK(sending.waiting);
    CHECK_FALSE(sending.can_review);
    CHECK_FALSE(sending.opposing_anchor());
    const auto old_stream = StepSnapshot::read(p, false, false);
    CHECK_FALSE(old_stream.waiting);
    CHECK_FALSE(old_stream.opposing_anchor());
    CHECK(old_stream.can_review); // Окончательный допуск проверяется отдельно.

    SECTION("the first node is the anchor of the first edge") {
        p.set_released_nodes(1);
        p.set_last_node_index(0);
        CHECK(read().opposing_anchor() == 0);
        p.set_released_nodes(0);
        CHECK_FALSE(read().opposing_anchor());
    }
    SECTION("approaching the boundary") {
        p.set_last_node_index(0);
        CHECK_FALSE(read().waiting);
        CHECK(read().can_review);
    }
    SECTION("rolling extension") {
        p.set_waiting_for_release(false);
        p.set_base_requested(true);
        CHECK_FALSE(read().waiting);
        CHECK(read().can_review);
    }
    SECTION("unconfirmed revision") {
        p.set_revision(4);
        CHECK_FALSE(read().waiting);
        CHECK_FALSE(read().can_review);
    }
    SECTION("rejected update") {
        p.set_update_rejected("no");
        CHECK_FALSE(read().waiting);
        CHECK_FALSE(read().can_review);
    }
    SECTION("no horizon") {
        p.set_total_nodes(p.released_nodes());
        CHECK_FALSE(read().waiting);
        CHECK_FALSE(read().can_review);
    }
    SECTION("no further revision") {
        p.set_revision(std::numeric_limits<std::uint32_t>::max());
        p.set_confirmed_revision(p.revision());
        CHECK(read().waiting);
        CHECK_FALSE(read().can_review);
    }
}

TEST_CASE("Approach index separates the released prefix, crossings and waiting goals", "[traffic-snapshot]") {
    const auto step = StepSnapshot::read(at_boundary(), true, false);
    IntersectionRequests requests;
    const auto peer = [&](const std::string& node) {
        return requests.sole_peer("floor", node, 0, [](auto) { return true; });
    };
    const std::vector<std::string> path{"A", "B", "X", "G"};
    CHECK(step.index_approach(requests, "floor", path, 1) == "G");
    CHECK(step.index_approach(requests, "other", path, 2) == "G");
    CHECK_FALSE(peer("A"));
    CHECK_FALSE(peer("B"));
    CHECK(peer("X") == 1);
    CHECK_FALSE(peer("G"));
    CHECK_FALSE(step.index_approach(requests, "floor", std::span(path).first(2), 3));
    CHECK_FALSE(StepSnapshot::read(at_boundary(), true, true).index_approach(requests, "floor", path, 3));
    CHECK(peer("X") == 1);
    const std::vector<std::string> moving_path{"A", "B", "Y", "H"};
    auto moving = step;
    moving.waiting = false;
    CHECK_FALSE(moving.index_approach(requests, "floor", moving_path, 3));
    CHECK(peer("Y") == 3);
    CHECK_FALSE(peer("H"));
}

TEST_CASE("The last visible waiting goal lies exactly at the lookahead limit", "[traffic-snapshot]") {
    constexpr auto horizon = GrantWindow::intersection_lookahead;
    const StepSnapshot step{1, true, true, true};
    std::vector<std::string> path;
    for (std::size_t i = 0; i < horizon + 3; ++i) path.push_back(std::to_string(i));
    IntersectionRequests near, far;
    CHECK(step.index_approach(near, "m", std::span(path).first(1 + horizon), 4) == path[horizon]);
    CHECK_FALSE(step.index_approach(far, "m", path, 5));
    const auto pending = [](auto) { return true; };
    CHECK(far.sole_peer("m", path[horizon], 0, pending) == 5);
    CHECK_FALSE(far.sole_peer("m", path[horizon + 1], 0, pending));
}

} // namespace
