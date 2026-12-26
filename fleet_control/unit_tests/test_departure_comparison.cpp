#include "traffic/DepartureQueue.hpp"
#include "missions/PassTrace.hpp"

#include <catch2/catch_test_macros.hpp>
#include <stdexcept>

namespace {
using namespace traffic;

// Два отдельных подъезда до встречного X–Y. За X и Y есть свободные выезды.
// A может остановиться на P, B может одновременно доехать до Q.
struct Crossing {
    Graph graph{.map_id = "local"};
    std::array<TrafficOccupant, 2> fleet{{
        {"alpha","local","A",true,true,0.2}, {"beta","local","B",true,true,0.2}}};
    const std::array<unsigned, 5> a{0,1,2,3,4}, b{5,6,3,2,7};
    const std::array<unsigned, 4> ea{0,1,2,3}, eb{4,5,6,7};
    std::array<StoppedPassage, 2> paths{{
        {a, {}, {}, true, false, ea, 2, true, "alpha"},
        {b, {}, {}, true, false, eb, 2, true, "beta"}}};
    std::array<PassageTiming, 2> bids{{
        {0, 0, {3, 0}, true, PassageCredit{2, 0}},
        {0, 0, {3, 0}, true, PassageCredit{2, 0}}}};
    std::array<std::size_t, 2> order{0, 1};
    PassageExit lead{0, 4, {}, {4, 4}};
    DepartureChecks checks{[](auto, auto) { return true; }, [](auto) { return true; }};

    Crossing() {
        graph.nodes = {{"A",-6,0}, {"P",-2,0}, {"X",0,0}, {"Y",3,0},
                       {"F",6,0}, {"B",3,6}, {"Q",3,2}, {"G",0,-3}};
        graph.edges = {{"AP",0,1,4}, {"PX",1,2,2}, {"XY",2,3,3}, {"YF",3,4,3},
                       {"BQ",5,6,4}, {"QY",6,3,2}, {"YX",3,2,3}, {"XG",2,7,3}};
        for (auto& path : paths) path.shared.set(2);
    }

    auto compare() const {
        return compare_departures(GrantWindow(graph, 1.0), {graph, fleet}, bids, paths, lead, order, checks);
    }
};
} // namespace

TEST_CASE("A shorter base only saves the independent approach, not the remaining wait",
          "[departure-comparison][group-passage]") {
    Crossing c;
    for (auto first : {0U, 1U}) {
        c.order = {first, 1 - first};
        c.lead.member = first;
        const auto v = c.compare();
        REQUIRE(v);
        REQUIRE(v->shorter);
        CHECK(v->current.order == v->shorter->order);
        CHECK(v->shorter->initial_edges == std::vector<std::size_t>{1,1});
        CHECK(v->shorter->wait[first] == 0);
        CHECK(v->shorter->wait[1 - first] > 0);
        const auto drive = GrantWindow(c.graph, 1.0).remaining_time(std::span(c.ea).first(1), {0,1});
        CHECK(v->current.total_wait - v->shorter->total_wait == drive);
        CHECK(v->current.last_exit - v->shorter->last_exit == drive);
        CHECK(v->shorter->last_exit > v->shorter->total_wait);
        REQUIRE(v->other_first.size() == 1);
        CHECK(v->other_first.front().order.front() == 1 - first);
        CHECK(v->other_first.front().last_exit == v->current.last_exit);
    }
}

TEST_CASE("A checked pair has a unique second member without an explicit order", "[departure-comparison]") {
    Crossing c;
    c.graph.nodes.push_back({"U",-2,-2});
    c.graph.nodes.push_back({"V",5,2});
    c.graph.edges.push_back({"PU",1,8,2});
    c.graph.edges.push_back({"QV",6,9,2});
    const GrantWindow window(c.graph, 1.0);
    const DepartureGeometry scene{c.graph, c.fleet};
    c.bids[1].rank.wait_ms = 9'000;
    std::vector<std::size_t> order;
    const auto first = plan_opposing_passage(window, c.bids, c.paths,
        c.checks.can_hold, {}, scene, {}, &order);
    REQUIRE(first);
    REQUIRE(first->member == 1);
    CHECK(order.empty());
    const auto v = compare_departures(window, scene, c.bids, c.paths, *first, order, c.checks);
    REQUIRE(v);
    REQUIRE(v->shorter);
    CHECK(v->current.order == std::vector<std::size_t>{1,0});
    CHECK(v->shorter->order == v->current.order);
    CHECK(order.empty());
}

TEST_CASE("A joint approach requires two legal stops and a free exit", "[departure-comparison]") {
    Crossing c;
    SECTION("occupied stop") {
        c.checks.can_hold = [](auto i, auto) { return i != 0; };
    }
    SECTION("approach would close a protected departure") {
        c.checks.together = [](auto lengths) { return lengths[0] == 0 || lengths[1] == 0; };
        const auto v = c.compare();
        REQUIRE(v);
        CHECK(v->usable_stops == 1);
        CHECK(v->joint_refusals == 1);
    }
    SECTION("stop overlaps the other road despite a different node id") {
        c.graph.nodes[1] = {"P", 0.1, 0.1};
    }
    SECTION("the follower has no legal stop before the crossing") {
        c.checks.can_hold = [](auto i, auto) { return i != 1; };
    }
    const auto v = c.compare();
    REQUIRE(v);
    CHECK_FALSE(v->shorter);
    CHECK(v->current.order == std::vector<std::size_t>{0,1});
}

TEST_CASE("Comparison does not override priority or seniority", "[departure-comparison]") {
    Crossing c;
    SECTION("different priority") { c.bids[0].credit->priority = 5; }
    SECTION("different score") { c.bids[0].rank.score = 7; }
    SECTION("older robot already yielded") {
        c.bids[0].credit->passed = 1;
        c.bids[0].rank.wait_ms = 80'000;
    }
    const auto v = c.compare();
    REQUIRE(v);
    CHECK(v->other_first.empty());
    CHECK(v->current.order.front() == 0);
}

TEST_CASE("Only a complete confirmed group can be compared", "[departure-comparison]") {
    Crossing c;
    SECTION("paused leader") { c.paths[0].ready = false; }
    SECTION("unknown robot footprint") { c.fleet[1].radius.reset(); }
    SECTION("missing exit") { c.lead.checked_edges[1] = 0; }
    SECTION("beyond horizon") { c.lead.checked_edges[1] = 5; }
    SECTION("different first base") { c.lead.edges = 2; }
    SECTION("different first robot") { c.lead.member = 1; }
    SECTION("duplicate") { c.order[1] = 0; }
    SECTION("unknown member") { c.order[1] = 2; }
    CHECK_FALSE(c.compare());
}

TEST_CASE("A diagnostic failure cannot change the comparison or issue a grant", "[departure-comparison]") {
    Crossing c;
    replay::PassTrace trace;
    const auto comparison = c.compare();
    REQUIRE(comparison);
    unsigned int writes = 0;
    const auto write = [&](auto) { ++writes; };
    trace.comparison("lead", *comparison);
    trace.configure("other", write);
    trace.comparison("lead", *comparison);
    CHECK(writes == 0);
    trace.configure("lead", [](auto) { throw std::runtime_error("diagnostic"); });
    trace.comparison("lead", *comparison);
    CHECK_FALSE(trace.selected("lead"));
    CHECK(comparison->choice == DepartureComparison::Choice::Current);
    trace.configure("lead", write);
    BaseManager manager;
    BaseGrant grant;
    grant.request.set_mission_id("lead");
    trace.comparison("lead", *comparison);
    CHECK_FALSE(trace.attempt(grant, manager, [](auto&) { return false; }));
    CHECK(manager.routes().empty());
    CHECK(writes == 3);
}

TEST_CASE("Only shorten a grant when the full grant prevents the joint approach",
          "[departure-queue][departure-comparison]") {
    Crossing c;
    const GrantWindow window(c.graph, 1.0);
    const DepartureGeometry scene{c.graph, c.fleet};
    using Choice = DepartureComparison::Choice;
    SECTION("two independent approaches need two shorter grants") {
        c.checks.together = [](auto n) { return n[0] == 1 && n[1] == 1; };
    }
    SECTION("full release keeps both approaches open") {}
    SECTION("invalid waiting place") {
        c.checks.can_hold = [](auto,auto) { return false; };
    }
    SECTION("other reservation rejects both grants") {
        c.checks.together = [](auto) { return false; };
    }
    auto options = c.compare();
    REQUIRE(options);
    choose_departure(window, scene, c.paths, c.bids, c.lead, c.checks, {}, *options);
    const std::array<std::size_t, 2> full{4,1}, joint{1,1};
    if (c.checks.together(joint) && !c.checks.together(full)) {
        CHECK(options->choice == Choice::Shorter);
        CHECK(options->chosen().initial_edges == std::vector<std::size_t>{1,1});
    } else {
        CHECK(options->choice == Choice::Current);
        CHECK(options->chosen().initial_edges == std::vector<std::size_t>{4,0});
    }
}
