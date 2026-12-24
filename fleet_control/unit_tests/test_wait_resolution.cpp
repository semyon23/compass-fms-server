#include <catch2/catch_test_macros.hpp>

#include "missions/WorkPoint.hpp"
#include "missions/YieldPlanner.hpp"
#include "traffic/DeadlockPlanner.hpp"
#include "traffic/TrafficWarnings.hpp"

#include <array>
#include <chrono>

namespace {
using namespace std::chrono_literals;
using Next = yielding::YieldPlanner::Next;
using traffic::WaitEdge;

struct Scenario {
    Mission job{.id="job", .map_id="store", .priority=2};
    Graph graph{.map_id="store", .version=1};
    traffic::ProtectedRoute base{"worker", "job/1/s0", "store", 1, {0}};
    std::vector<traffic::TrafficOccupant> fleet{{"idle", "store", "B"}, {"other", "store", "C"}};
    std::vector<const Mission*> active;
    bool confirmed = false;
    std::string writing;
    std::map<std::string, work_point::Visit> visits;
    yielding::YieldPlanner planner;
    yielding::Boundary at{job, base, 4, 1000};

    Scenario() {
        graph.nodes = {{"A", 0, 0}, {"B", 3, 0}, {"C", 6, 0}, {"P", 3, 3}, {"Q", 6, 3}};
    }

    Next review(bool searched = false) {
        const yielding::Observations read{
            [&](const std::string& robot) { return visits.contains(robot) ? &visits.at(robot) : nullptr; },
            [&](const Mission&) { return confirmed; },
            [&](const std::string& id) { return id == writing; }};
        return planner.review(at, fleet, active, read, !writing.empty(), searched);
    }

    Mission move() {
        const traffic::TransitYield plan{{{"idle", {{1, 3}, {1}, 3}}, {"other", {{2, 4}, {2}, 3}}}, 7};
        auto request = planner.propose(at, graph, plan);
        REQUIRE(request);
        return yielding::make_mission(*request, at.now_ms);
    }
};
}

TEST_CASE("A yield starts one move and waits only for its own pending write and base", "[wait-resolution][yield-planner]") {
    Scenario s;
    REQUIRE(s.review() == Next::FindExit);
    const auto move = s.move();
    CHECK(move.requested_robot_id == "idle");
    CHECK(move.yield_from == "B");
    REQUIRE(move.steps.size() == 1);
    CHECK(move.steps.front().node_id == "P");
    REQUIRE(move.transit_yield);
    CHECK(move.transit_yield->until_ms == 31'000);
    CHECK_FALSE(s.planner.requested("idle"));
    s.planner.started(move);
    CHECK(s.planner.requested("idle"));
    CHECK_FALSE(s.planner.requested("other"));

    const traffic::TransitYield repeated{{{"idle", {{1, 3}, {1}, 3}}}, 3.5};
    CHECK_FALSE(s.planner.propose(s.at, s.graph, repeated));
    s.writing = "unrelated";
    CHECK(s.review() == Next::CheckRoute);
    s.writing = move.id;
    CHECK(s.review() == Next::AwaitBase);
    s.writing.clear();
    s.active = {&move};
    for (auto now : {1300, 7500, 30'999}) {
        s.at.now_ms = now;
        CHECK(s.review(true) == Next::AwaitBase);
    }
    s.confirmed = true;
    CHECK(s.review() == Next::CheckRoute);
    s.confirmed = false;
    s.at.now_ms = 31'000;
    CHECK(s.review() == Next::CheckRoute);
    CHECK(s.planner.budget_seconds({}, 0, s.at.now_ms) == 0);
    const traffic::TransitYield late{{{"other", {{2, 4}, {2}, 1}}}, 1.5};
    CHECK_FALSE(s.planner.propose(s.at, s.graph, late));
}

TEST_CASE("A restart restores the original deadline and excludes completed moves", "[wait-resolution][yield-planner]") {
    Scenario s;
    const auto move = s.move();
    s.visits.emplace("idle", work_point::Visit{"store", "P", 5000, move.transit_yield});
    s.at.now_ms = 28'000;
    REQUIRE(s.review() == Next::FindExit);
    CHECK(s.planner.requested("idle"));
    CHECK(s.planner.budget_seconds({}, 8, s.at.now_ms) == 3);
    traffic::GateResult gate;
    gate.detour = routing::Route{{}, {}, 8.5};
    CHECK(s.planner.budget_seconds(gate, 8, s.at.now_ms) == traffic::TransitYield::state_margin_seconds);

    traffic::TransitYield two{{{"other", {{2, 4}, {2}, 1}}, {"third", {{1, 3}, {1}, 1}}}, 3};
    CHECK_FALSE(s.planner.propose(s.at, s.graph, two));
    two.moves.pop_back();
    auto request = s.planner.propose(s.at, s.graph, two);
    REQUIRE(request);
    REQUIRE(request->transit);
    CHECK(request->transit->until_ms == move.transit_yield->until_ms);
    const auto second = yielding::make_mission(*request, s.at.now_ms);
    s.planner.started(second);
    CHECK(s.review() == Next::CheckRoute);
    ++s.at.revision;
    CHECK(s.review() == Next::FindExit);
    CHECK_FALSE(s.planner.requested("idle"));
    CHECK_FALSE(s.planner.requested("other"));
}

TEST_CASE("An unrelated yield cannot take ownership of this wait", "[wait-resolution][yield-planner]") {
    Scenario s;
    auto move = s.move();
    s.active.push_back(&move);
    SECTION("same map and another boundary") {
        s.base.key = "job/2/s0";
        CHECK(s.review() == Next::CheckRoute);
        CHECK_FALSE(s.planner.requested("idle"));
        move.state = "CANCELING";
        CHECK(s.review() == Next::FindExit);
    }
    SECTION("other map") {
        move.map_id = "another";
        CHECK(s.review() == Next::FindExit);
        CHECK(s.review(true) == Next::CheckRoute);
    }
    SECTION("a helper cannot ask a second helper to clear its own route") {
        s.job.yield_from = "A";
        CHECK(s.review() == Next::CheckRoute);
    }
    SECTION("duplicate visits preserve the earliest deadline") {
        auto visit = *move.transit_yield;
        visit.until_ms = 2200;
        s.visits.emplace("idle", work_point::Visit{"store", "P", 1010, visit});
        move.state = "CANCELING";
        CHECK(s.review() == Next::FindExit);
        CHECK(s.planner.budget_seconds({}, 0, 1200) == 1);
        s.at.now_ms = 2200;
        CHECK(s.review() == Next::CheckRoute);
    }
}

TEST_CASE("A work point request keeps the service mission contract", "[wait-resolution][yield-planner]") {
    // Начало и конец служебных выездов в B21 и A. Промежуточный путь пересчитывает допуск.
    for (const auto& request : std::array{
            yielding::Request{"map-sh47ao", 1, "amr-06", "n058", "n050", {}},
            yielding::Request{"map-sh47ao", 1, "amr-04", "n064", "n086", {}}}) {
        const auto m = yielding::make_mission(request, 9876);
        CHECK(m.id.starts_with("fms-yield-"));
        CHECK(m.name == "Clear work point " + request.from);
        CHECK(m.state == "QUEUED");
        CHECK(m.robot_id.empty());
        CHECK(m.requested_robot_id == request.robot);
        CHECK(m.map_id == request.map);
        CHECK(m.priority == request.priority);
        CHECK(m.created_at_ms == 9876);
        CHECK(m.updated_at_ms == m.created_at_ms);
        REQUIRE(m.steps.size() == 1);
        CHECK(m.step_states.size() == 1);
        CHECK(m.steps.front().node_id == request.to);
        CHECK(m.yield_from == request.from);
        CHECK_FALSE(m.transit_yield);
    }
}

TEST_CASE("Only one eligible pair gets a search, even across maps", "[wait-resolution][deadlock-review]") {
    traffic::DeadlockPlanner planner;
    const traffic::GrantTime now{};
    std::array waits{WaitEdge{"a","b","hall",true,false,false}, WaitEdge{"b","a","hall",true,true,false},
                     WaitEdge{"c","d","yard",true,false,false}, WaitEdge{"d","c","yard",true,false,false}};
    auto result = planner.review(waits, now);
    REQUIRE(result.pair);
    CHECK((result.pair->index == std::array<std::size_t,2>{0,1}));
    CHECK(result.pair->check_next_goal);
    CHECK(result.cyclic == std::vector<bool>(4, true));

    std::swap(waits[0], waits[1]);
    result = planner.review(waits, now + 1ms);
    REQUIRE(result.pair);
    CHECK((result.pair->index == std::array<std::size_t,2>{2,3}));
    CHECK_FALSE(result.pair->check_next_goal);
    CHECK_FALSE(planner.review(waits, now + 1999ms).pair);
    result = planner.review(waits, now + 2s);
    REQUIRE(result.pair);
    CHECK(result.pair->check_next_goal);
}

TEST_CASE("A postponed or issued member breaks the cycle before planning", "[wait-resolution][deadlock-review]") {
    traffic::DeadlockPlanner planner;
    std::array waits{WaitEdge{"a","b","m",true,false,false}, WaitEdge{"b","a","m",true,false,true}};
    auto review = planner.review(waits, {});
    CHECK_FALSE(review.pair);
    CHECK(review.cyclic == std::vector<bool>(2, false));
    waits[1].handled = false;
    waits[0].can_replace_tail = false;
    CHECK_FALSE(planner.review(waits, {}).pair);
    waits[0].can_replace_tail = true;
    waits[0].map = "other";
    CHECK_FALSE(planner.review(waits, {}).pair);
    waits[0].map = "m";
    CHECK(planner.review(waits, {}).pair.has_value());
}

TEST_CASE("A three-robot cycle is reported without a pair maneuver", "[wait-resolution][deadlock-review]") {
    traffic::DeadlockPlanner planner;
    const std::array waits{WaitEdge{"tail","a","m",true,false,false}, WaitEdge{"a","b","m",true,false,false},
                           WaitEdge{"b","c","m",true,false,false}, WaitEdge{"c","a","m",true,false,false}};
    const auto review = planner.review(waits, {});
    CHECK_FALSE(review.pair);
    CHECK((review.cyclic == std::vector<bool>{false, true, true, true}));
}

TEST_CASE("Warnings reflect actual admission and the ten-second threshold", "[wait-resolution][traffic-warnings]") {
    const std::string mission = "job", robot = "one";
    traffic::TrafficWarnings log;
    traffic::TrafficWarnings::Wait w{mission,robot,"J","occupied",9999,false,true,false,false};
    log.observe(w);
    REQUIRE(log.entries().size() == 1);
    CHECK_FALSE(log.entries().back().raise);
    w.wait_ms = 10'000;
    log.observe(w);
    CHECK(log.entries().back().raise);
    w.blocker_busy = true;
    log.observe(w);
    CHECK_FALSE(log.entries().back().raise);
    w.blocker_stopped = false;
    w.cyclic = true;
    log.observe(w);
    CHECK(log.entries().back().raise);
    CHECK(log.entries().back().detail == "one at J: mutual wait; occupied");
    // Успешная выдача снимает предупреждение только у получившего её робота.
    traffic::TrafficWarnings after;
    w.issued = true;
    after.observe(w);
    CHECK(after.entries().empty());
}

TEST_CASE("A queued yield survives missing observations and checks its origin before dispatch",
          "[wait-resolution][yield-planner]") {
    using namespace yielding;
    auto move = make_mission({"map", 1, "idle", "B", "P", {}}, 6000);
    CHECK(review_queued(move, {}, false) == QueuedAction::Keep);
    CHECK(review_queued(move, Position{"map", "B"}, false) == QueuedAction::Keep);
    CHECK(review_queued(move, Position{"map", "P"}, false) == QueuedAction::OriginCleared);
    CHECK(review_queued(move, Position{"other", "B"}, false) == QueuedAction::OriginCleared);
    move.transit_yield = TransitYieldContext{"job", "base", 2, 6500};
    CHECK(review_queued(move, Position{"map", "P"}, true) == QueuedAction::TransitExpired);
    CHECK(review_queued(move, {}, true) == QueuedAction::TransitExpired);
    CHECK(move.state == "QUEUED");
    move.yield_from.clear();
    CHECK(review_queued(move, Position{"map", "P"}, false) == QueuedAction::Keep);
}
