#include "missions/ExitReview.hpp"
#include "missions/TurnSearch.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <chrono>

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using Result = ExitReview::Result;
using Clock = ExitConfirmation::Clock;

struct AtExit {
    ProtectedRoute owner{"W", "w/0/s0", "map", 7, {0}, {}};
    ProtectedRoute leader{"L", "l/0/s0", "map", 7, {1, 2, 3}, {0, 1}};
    Mission job{.id="l", .robot_id="L", .state="RUNNING", .current_step=0};
    fms::v1::MoveProgress move;
    fms::v1::RobotStatus state;
    ExitConfirmation saved{owner.key, leader.key, "l", "L", 3, 5, 1, 7, 0, 3, 19, Clock::time_point{} + 1s};
    ExitReview review{owner, "map", 3, true, 19, 100000, Clock::time_point{}};
    ExitReview::Peer peer{&job, &leader, &state, &move, nullptr, 1};
    std::map<std::string, DetourWait> waits;
    bool stop = true, clear = true;
    int stops{}, probes{};

    AtExit() {
        move.set_revision(5);
        move.set_confirmed_revision(4);
        move.set_last_node_id("L1");
        move.set_released_nodes(3);
        state.set_robot_id("L");
        state.set_mission_id("l");
        state.set_last_node_id("L1");
        state.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
        state.set_operating_mode(fms::v1::OPERATING_MODE_AUTOMATIC);
        state.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
        state.set_localized(true);
        state.mutable_pose()->set_map_id("map");
        state.mutable_last_state_at()->set_seconds(100);
        state.mutable_observed_order()->set_order_id("l-s0");
        state.mutable_observed_order()->set_update_id(4);
    }

    Result run() {
        const auto result = review.check(saved, peer,
            [&](auto at) { ++stops; CHECK(at == owner.nodes.back()); return stop; },
            [&](const auto& route) { ++probes; CHECK(&route == &leader); return clear; });
        return ExitReview::apply(saved, result, peer.base, "w", waits);
    }
};

TEST_CASE("Only matching reports hand the exit back to route selection", "[saved-passage][exit-confirmation]") {
    AtExit f;
    const auto original = f.leader;
    const auto robot_first = GENERATE(true, false);
    if (robot_first) f.state.mutable_observed_order()->set_update_id(5);
    else f.move.set_confirmed_revision(5);
    REQUIRE(f.run() == Result::Pending);
    f.review.tick = f.saved.until - 1ms;
    CHECK(f.run() == Result::Pending);
    CHECK(f.waits.empty());
    f.move.set_confirmed_revision(5);
    f.state.mutable_observed_order()->set_update_id(5);
    SECTION("same order, no physical progress") {
        REQUIRE(f.run() == Result::Confirmed);
        REQUIRE(f.waits.contains("w"));
        CHECK(f.waits.at("w").blocker_order == DetourOrder{7, 5});
    }
    SECTION("at the deadline the proof is already too late") {
        f.review.tick = f.saved.until;
        REQUIRE(f.run() == Result::Expired);
        REQUIRE(f.waits.contains("w"));
        CHECK_FALSE(f.waits.at("w").blocker_order);
    }
    CHECK(f.probes == 2);
    CHECK(f.waits.at("w").until == Clock::time_point{} + 1s);
    CHECK(f.leader == original);
}

TEST_CASE("Changing a saved exit invalidates only its proof", "[saved-passage][exit-confirmation]") {
    AtExit f;
    const auto original = f.leader;
    SECTION("different attempt") { ++f.peer.attempt; }
    SECTION("new stream") { ++f.review.epoch; }
    SECTION("closed mission") { f.peer.mission = nullptr; }
    SECTION("finished leader") { f.job.state = "COMPLETED"; }
    SECTION("new step") { f.job.current_step = 1; }
    SECTION("changed robot") { f.job.robot_id = "other"; }
    SECTION("former boundary") { f.review.at_boundary = false; }
    SECTION("missing base") { f.peer.base = nullptr; }
    SECTION("stale dispatch plan") { f.peer.progress = nullptr; }
    SECTION("unknown robot") { f.peer.state = nullptr; }
    SECTION("map changed") { f.state.mutable_pose()->set_map_id("other"); }
    SECTION("unknown pose") { f.state.set_localized(false); }
    SECTION("paused leader") { f.state.set_paused(true); }
    SECTION("next update") { f.state.mutable_observed_order()->set_update_id(6); }
    SECTION("unrelated order") { f.state.mutable_observed_order()->set_order_id("other-s0"); }
    SECTION("changed waiting base") { ++f.review.revision; }
    SECTION("cannot stop") { f.stop = false; }
    SECTION("new reservation after earlier admission") { f.clear = false; }
    SECTION("undated State") { f.state.clear_last_state_at(); }
    SECTION("future State") { --f.review.now_ms; }
    SECTION("last valid millisecond") {
        f.review.now_ms += DetourTiming::state_interval;
        CHECK(f.run() == Result::Pending);
        ++f.review.now_ms;
        f.probes = 0;
    }
    REQUIRE(f.run() == Result::Replan);
    CHECK(f.probes == (f.clear ? 0 : 1));
    CHECK(f.waits.empty());
    CHECK(f.leader == original);
}

TEST_CASE("A group or a rolling extension keeps the existing wait", "[saved-passage][exit-confirmation]") {
    AtExit f;
    f.state.set_driving(true);
    f.move.set_confirmed_revision(5);
    f.state.mutable_observed_order()->set_update_id(5);
    auto prior = f.saved.handoff(f.leader, Result::Confirmed);
    prior.until += 4s;
    prior.blocker_order = DetourOrder{7, 4};
    prior.reason = "original";
    f.waits.emplace("w", prior);
    SECTION("the group owns the remaining queue") {
        f.saved.queued_exit = true;
        if (GENERATE(false, true)) f.review.tick = f.saved.until;
        CHECK(f.run() == (f.review.tick < f.saved.until ? Result::Confirmed : Result::Expired));
        CHECK(f.waits.at("w").blocker_order == prior.blocker_order);
    }
    SECTION("a moving leader extended its route") {
        f.saved.extended_from = 2;
        f.stop = false;
        SECTION("advance only the revision") {
            REQUIRE(f.run() == Result::Confirmed);
            CHECK(f.waits.at("w").blocker_order == DetourOrder{7, 5});
        }
        SECTION("expired proof") {
            f.review.tick = f.saved.until;
            REQUIRE(f.run() == Result::Expired);
            CHECK_FALSE(f.waits.at("w").blocker_order);
        }
        SECTION("wait already ended") {
            f.waits.clear();
            REQUIRE(f.run() == Result::Replan);
            CHECK(f.waits.empty());
            return;
        }
        CHECK(f.stops == 0);
    }
    CHECK(f.waits.at("w").until == prior.until);
    CHECK(f.waits.at("w").reason == prior.reason);
}

TEST_CASE("Saved queues consume one search budget and reuse no orphaned requests",
          "[saved-passage][passage-order][route-alternatives]") {
    Graph g;
    g.map_id = "map";
    g.version = 2;
    g.nodes.resize(4);
    g.edges = {{"AB",0,1,1}, {"BC",1,2,1}, {"BA",1,0,1}, {"AD",0,3,2}, {"DC",3,2,2}};
    routing::Router router(g, 1.);
    ProtectedRoute plan{"A","a","map",2,{0,1,2},{0,1}}, other{"B","b","map",2,{1,0},{2}};
    TurnRoutes::Bases held{{"A", {"A","a","map",2,{0},{}}}, {"B", {"B","b","map",2,{1},{}}}};
    GroupTurn turn;
    turn.epoch = 7;
    turn.leader = "L";
    turn.key = "l";
    turn.route = plan;
    turn.order = DepartureOrder{{{"L","l",0,{3}},{"A","a",0,{0,1}},{"B","b",0,{2}}},"map",2,1,7};
    std::map<std::string, GroupTurn> turns{{"a",turn},{"inactive",turn},{"stale",turn},{"pair",turn}};
    turns.at("inactive").active = false;
    turns.at("stale").epoch = 6;
    turns.at("pair").order.reset();
    const std::map<std::string, DepartureOrder> orders;
    const BranchGuard guard{turns,orders,7};
    int reads = 0;
    const auto input = [&](const GroupTurn& current) -> std::optional<TurnSearch::Input> {
        ++reads;
        auto group = TurnRoutes::collect(current, held, [&](const auto& base) {
            return TurnRoutes::Approach{base.robot == "A" ? plan : other, 0};
        });
        if (!group) return {};
        return TurnSearch::Input{g, router, std::move(*group)};
    };
    RouteAlternatives cache;
    const TurnSearch first(guard, held, cache, input);
    REQUIRE(reads == 1);
    REQUIRE(first.ready("a"));
    CHECK_FALSE(first.ready("stale"));
    CHECK(first.ready("a")->paths.paths.at(0).nodes == std::vector<std::uint32_t>{0,3,2});
    RouteAlternatives baseline;
    const auto group = input(turn);
    REQUIRE(group);
    const auto request = group->routes.request(g, router, held);
    const auto expected = baseline.cycle(std::span(&request, 1));
    CHECK(expected.expanded > 0);
    CHECK(first.remaining() == RouteAlternatives::limit - expected.expanded);
    const TurnSearch same(guard, held, cache, input);
    CHECK(same.remaining() == RouteAlternatives::limit);
    turns.at("a").active = false;
    const TurnSearch idle(guard, held, cache, input);
    CHECK(idle.empty());
    turns.at("a").active = true;
    const TurnSearch again(guard, held, cache, input);
    CHECK(again.remaining() == first.remaining());
}

TEST_CASE("Two maps share a single pass and resume unfinished searches",
          "[saved-passage][route-alternatives]") {
    // Каждому объезду нужно чуть больше половины лимита. За один проход
    // оба не поместятся. Повторный расчёт должен продолжить оба поиска.
    constexpr std::uint32_t goal = RouteAlternatives::limit / 2 + 1;
    Graph east;
    east.map_id = "east";
    east.version = 2;
    east.nodes.resize(goal + 1);
    east.edges = {{"direct",0,goal,1}, {"opposing",goal,0,1}};
    for (std::uint32_t i = 0; i < goal; ++i)
        east.edges.push_back({.from=i, .to=i+1, .length=1});
    Graph west = east;
    west.map_id = "west";
    routing::Router a(east, 1.), b(west, 1.);
    TurnRoutes::Bases held;
    std::map<std::string, GroupTurn> turns;
    for (const auto& map : {east.map_id, west.map_id}) {
        const auto robot = map + "-A", peer = map + "-B";
        held[robot] = {robot, robot, map, 2, {0}, {}};
        held[peer] = {peer, peer, map, 2, {goal}, {}};
        auto& turn = turns[robot];
        turn.route = {robot, robot, map, 2, {0, goal}, {0}};
        turn.leader = map + "-L";
        turn.key = map + "-leader";
        turn.order = DepartureOrder{{{turn.leader,turn.key,0,{2}}, {robot,robot,0,{0}}, {peer,peer,0,{1}}},
                                    map,2,1,7};
        turn.epoch = 7;
    }
    const std::map<std::string, DepartureOrder> orders;
    const BranchGuard guard{turns, orders, 7};
    const auto input = [&](const GroupTurn& turn) -> std::optional<TurnSearch::Input> {
        auto routes = TurnRoutes::collect(turn, held, [&](const auto& base) {
            const ProtectedRoute peer{base.robot, base.key, base.map, 2, {goal, 0}, {1}};
            return TurnRoutes::Approach{base.robot == turn.route.robot ? turn.route : peer, 0};
        });
        if (!routes) return {};
        const bool right = turn.route.map == east.map_id;
        return TurnSearch::Input{right ? east : west, right ? a : b, std::move(*routes)};
    };
    RouteAlternatives cache;
    const TurnSearch first(guard, held, cache, input);
    CHECK(first.remaining() == 0);
    const TurnSearch second(guard, held, cache, input);
    CHECK(second.remaining() > 0);
    for (const auto& [id, turn] : turns) {
        CHECK_FALSE(first.ready(id));
        const auto options = second.ready(id);
        REQUIRE(options);
        CHECK(options->paths.paths.at(0).edges.size() == goal);
    }
}
} // namespace
