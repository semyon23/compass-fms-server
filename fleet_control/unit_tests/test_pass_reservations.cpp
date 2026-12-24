#include "traffic/GrantQueue.hpp"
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
    CHECK_THROWS_AS(pass.record(manager.routes().at("R"), 2), std::logic_error);
    CHECK(pass.count() == 0);
    CHECK(view == start.held());

    REQUIRE(extend(manager, "R"));
    const auto change = pass.record(manager.routes().at("R"), 2);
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
    CHECK_THROWS_AS(pass.record(manager.routes().at("R"), 2), std::logic_error);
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
    CHECK_THROWS_AS(pass.record(manager.routes().at("R"), 2), std::logic_error);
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
        pass.record(manager.routes().at(id), 2);
        REQUIRE(pass.changes_since(n).size() == 1);
        CHECK(pass.changes_since(n)[0].route->robot == id);
        CHECK(pass.changes_since(0).front().route == first);
        CHECK(start.base(id) == initial(id));
    }
    REQUIRE(pass.full());
    CHECK_THROWS_AS(pass.record(manager.routes().at(std::to_string(PassReservations::limit)), 2), std::logic_error);
    CHECK(pass.count() == PassReservations::limit);
    const TrafficSnapshot next(1, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations fresh(next);
    CHECK(fresh.count() == 0);
    CHECK(fresh.held() == pass.held());
}

TEST_CASE("Only the unchanged linked pair may keep its order after a grant", "[grant-queue]") {
    using namespace grant_queue;
    auto a = initial("front");
    a.reached = 0;
    const auto b = initial("rear");
    const LinkedTurns linked{{a.robot, {b.robot, 4, a, true}}, {b.robot, {a.robot, 4, b, true}}};
    const Review pair{.order_sensitive = true, .linked_approach = true};
    const Review leader{.linked_first = true};
    const Review ordinary{};
    CHECK(ordinary.select(false, {}, {}, b) == Check::Current);
    CHECK(leader.select(false, linked, {}, a) == Check::Route);
    CHECK(pair.select(false, linked, {}, b) == Check::Route);
    CHECK(pair.select(true, linked, {}, b) == Check::Replan);
    auto issued = a;
    const std::array<ForkReview::Growth, 2> changes{{{&issued, 1, 0}, {&b, 1, 0}}};
    const auto one = std::span(changes).first(1);
    CHECK(pair.select(true, linked, one, b) == Check::Route);
    CHECK(pair.select(true, linked, changes, b) == Check::Replan);
    CHECK(pair.select(true, linked, one, initial("stranger")) == Check::Replan);
    // Даже у того же лидера допуск мог изменить границу.
    issued.nodes.pop_back();
    issued.edges.pop_back();
    issued.reached = 0;
    CHECK(pair.select(true, linked, one, b) == Check::Replan);
}

TEST_CASE("Checking the exit cannot release it or mutate the proposal", "[grant-queue]") {
    Graph graph;
    graph.nodes.resize(8);
    graph.edges = {{"XY", 4, 7, 3}, {"AX", 2, 4, 3}};
    auto proposal = initial("rear");
    proposal.edges = {1};
    const auto original = proposal;
    bool free = false, admitted = false;
    int checks = 0;
    const auto clear = [&](const auto& route) {
        CHECK(route.nodes == std::vector<std::uint32_t>{2,4,7});
        CHECK(route.edges == std::vector<std::uint32_t>{1,0});
        return free;
    };
    const auto stop = [&](auto next) { ++checks; CHECK(next == 7); return admitted; };
    CHECK_FALSE(grant_queue::exit_clear(graph, proposal, 0, clear, stop));
    CHECK(checks == 0);
    free = true;
    CHECK_FALSE(grant_queue::exit_clear(graph, proposal, 0, clear, stop));
    admitted = true;
    CHECK(grant_queue::exit_clear(graph, proposal, 0, clear, stop));
    CHECK(checks == 2);
    CHECK(proposal == original);
}

TEST_CASE("Only a unique follower on this map can change the order", "[grant-queue][following-passage]") {
    Graph graph;
    graph.nodes.resize(5);
    graph.edges = {{"AX", 0, 3, 12}, {"BX", 1, 3, 2}, {"CX", 2, 3, 5}, {"XY", 3, 4, 4}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array a{0U,3U,4U}, b{1U,3U,4U}, c{2U,3U,4U};
    constexpr std::array ea{0U,3U}, eb{1U,3U}, ec{2U,3U};
    std::array<grant_queue::Follower, 3> bids{{
        {"floor", {a,ea,0}, {1,0}}, {"floor", {b,eb,0}, {1,0}}, {"floor", {c,ec,0}, {1,0}}}};
    const auto first = [&](auto n) {
        return grant_queue::first_follower(window, n, [&](auto i) { return bids.at(i); });
    };
    CHECK(first(1) == 0);
    CHECK(first(2) == 1);
    CHECK(first(3) == 0);
    std::swap(bids[0], bids[1]);
    CHECK(first(3) == 0);
    std::swap(bids[0], bids[1]);
    bids[1].map = "other";
    CHECK(first(2) == 0);
    CHECK(first(3) == 2);
}

TEST_CASE("Earlier grants, the ranked queue and followers share one pass limit", "[grant-queue][pass-reservations]") {
    BaseManager manager;
    for (std::size_t n = 0; n < PassReservations::limit + 3; ++n)
        manager.restore_missing(initial(std::to_string(n)));
    const TrafficSnapshot start(0, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const auto reserve = [&](PassReservations& work, std::size_t n) {
        const auto id = std::to_string(n);
        REQUIRE(extend(manager, id));
        work.record(manager.routes().at(id), 2);
    };
    const auto n = PassReservations::limit - 2;
    for (std::size_t i = 0; i < n; ++i) reserve(pass, i);
    const std::array<std::size_t, 2> order{1, 0};
    std::vector<std::size_t> checked;
    bool reject = true;
    SECTION("one refusal leaves room for one follower") {}
    SECTION("two extensions consume both slots") { reject = false; }
    SECTION("the first queue already spent the budget") {
        reserve(pass, n + 3);
        reserve(pass, n + 4);
    }
    const bool full = pass.full();
    grant_queue::serve(order, 2, [&] { return pass.full(); }, [&](auto i) {
        checked.push_back(i);
        if (reject && i == 1) {
            REQUIRE_FALSE(extend(manager, std::to_string(n + i), 1));
            return;
        }
        reserve(pass, n + i);
    }, [&](auto j) {
        checked.push_back(j + 2);
        reserve(pass, n + j + 2);
    });
    if (full) CHECK(checked.empty());
    else if (reject) CHECK(checked == std::vector<std::size_t>{1,0,2});
    else CHECK(checked == std::vector<std::size_t>{1,0});
    REQUIRE(pass.full());
    // В новом проходе берём свежий снимок. Последняя заявка ещё не получила команду.
    const std::size_t later = full ? n : n + 3;
    CHECK_FALSE(manager.commands().contains(std::to_string(later)));
    const TrafficSnapshot next(1, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations fresh(next);
    grant_queue::serve({}, 1, [&] { return fresh.full(); }, [](auto) { FAIL("empty ranked queue"); },
        [&](auto) { reserve(fresh, later); });
    CHECK(fresh.count() == 1);
    CHECK(fresh.base(std::to_string(later)).nodes.back() == 7);
}

} // namespace
