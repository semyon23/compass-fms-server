#include "missions/PassReservations.hpp"
#include "missions/BaseManager.hpp"
#include <catch2/catch_test_macros.hpp>
#include <google/protobuf/util/time_util.h>

#include <stdexcept>
#include <type_traits>

namespace {
using namespace traffic;

static_assert(!std::is_copy_constructible_v<PassReservations>);

ProtectedRoute initial(const std::string& robot) {
    return {robot, robot + "/0/s0", "floor", 3, {2, 4}, {6}, 1};
}

bool extend(BaseManager& manager, const std::string& robot, std::uint32_t attempt = 0) {
    auto route = manager.routes().at(robot);
    BaseGrant::Progress p;
    p.set_last_node_index(route.reached);
    p.set_total_nodes(4);
    p.set_released_nodes(route.nodes.size());
    p.set_revision(2);
    p.set_confirmed_revision(2);
    p.set_waiting_for_release(true);
    route.nodes.insert(route.nodes.end(), {7, 9});
    route.edges.insert(route.edges.end(), {8, 10});
    auto grant = BaseGrant::extend(robot, 0, p, std::move(route));
    grant.limit(3);
    return manager.reserve(std::move(grant), p, attempt, {GrantKind::Extension}, {});
}

TEST_CASE("A pass sees the accepted prefix immediately without confirming a State",
          "[pass-reservations]") {
    BaseManager manager;
    manager.restore_missing(initial("R"));
    fms::v1::RobotStatus status;
    status.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
    status.mutable_observed_order()->set_idle(true);
    status.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
    *status.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(1000);
    unsigned reads = 0;
    const TrafficSnapshot start(1030, {{"R", "floor", "W"}}, manager.routes(),
        [&](const auto&) { ++reads; return &status; });
    PassReservations pass(start);
    const auto& view = pass.held();
    const auto* slot = &pass.base("R");
    REQUIRE(start.state_time("R") == 1000);

    // Устаревшая попытка не добавляет изменений. Прежняя заявка остаётся действительной.
    REQUIRE_FALSE(extend(manager, "R", 1));
    CHECK(pass.changes_since(0).empty());
    CHECK_THROWS_AS(pass.record(manager, "R", 2), std::logic_error);
    CHECK(pass.count() == 0);
    CHECK(view == start.held());

    REQUIRE(extend(manager, "R"));
    const auto change = pass.record(manager, "R", 2);
    REQUIRE(pass.count() == 1);
    CHECK(&change.before == &start.base("R"));
    CHECK(change.before == initial("R"));
    CHECK(&change.after == slot);
    CHECK(change.after == manager.routes().at("R"));
    CHECK(view.front().nodes == std::vector<std::uint32_t>{2, 4, 7});
    CHECK(start.held().front().nodes == std::vector<std::uint32_t>{2, 4});
    CHECK(change.after.reached == change.before.reached);
    CHECK(start.state_time("R") == 1000);
    CHECK(reads == 1);
    CHECK(manager.commands().at("R").state() == ExtensionCommand::State::DispatchPending);
    REQUIRE(pass.changes_since(0).size() == 1);
    CHECK(pass.changes_since(0).front().route == slot);
    CHECK(pass.changes_since(0).front().first == 2);
    CHECK(pass.changes_since(0).front().revision == 2);
    CHECK(pass.changes_since(1).empty());
    CHECK_THROWS_AS(pass.changes_since(2), std::logic_error);
    CHECK_THROWS_AS(pass.record(manager, "R", 2), std::logic_error);
    CHECK(pass.count() == 1);
}

TEST_CASE("A different owner, progress or old edge cannot replace an issued base",
          "[pass-reservations]") {
    auto before = initial("R");
    const TrafficSnapshot start(0, {}, {{"R", before}}, [](const auto&) { return nullptr; });
    PassReservations pass(start);
    BaseManager manager;
    auto wrong = before;
    wrong.nodes.push_back(8);
    wrong.edges.push_back(2);
    SECTION("other order") { wrong.key = "R/1/s0"; }
    SECTION("other version") { ++wrong.version; }
    SECTION("changed progress") { ++wrong.reached; }
    SECTION("changed node") { wrong.nodes[0] = 9; }
    SECTION("changed edge") { wrong.edges[0] = 7; }
    SECTION("node without edge") { wrong.edges.pop_back(); }
    manager.restore_missing(wrong);
    CHECK_THROWS_AS(pass.record(manager, "R", 2), std::logic_error);
    CHECK(pass.count() == 0);
    CHECK(pass.held() == start.held());
}

TEST_CASE("Reservations keep stable addresses and a bounded list of changes",
          "[pass-reservations]") {
    BaseManager manager;
    for (std::size_t n = 0; n <= PassReservations::limit; ++n)
        manager.restore_missing(initial(std::to_string(n)));
    const TrafficSnapshot start(0, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const auto* first = &pass.base("0");
    for (std::size_t n = 0; n < PassReservations::limit; ++n) {
        const auto id = std::to_string(n);
        REQUIRE_FALSE(pass.full());
        REQUIRE(extend(manager, id));
        pass.record(manager, id, 2);
        REQUIRE(pass.changes_since(n).size() == 1);
        CHECK(pass.changes_since(n)[0].route->robot == id);
        CHECK(pass.changes_since(0).front().route == first);
        CHECK(start.base(id) == initial(id));
    }
    REQUIRE(pass.full());
    CHECK_THROWS_AS(pass.record(manager, std::to_string(PassReservations::limit), 2), std::logic_error);
    CHECK(pass.count() == PassReservations::limit);
    const TrafficSnapshot next(1, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations fresh(next);
    CHECK(fresh.count() == 0);
    CHECK(fresh.held() == pass.held());
}
} // namespace
