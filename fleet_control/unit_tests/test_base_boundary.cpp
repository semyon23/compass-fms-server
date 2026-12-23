#include "traffic/BaseBoundary.hpp"
#include <catch2/catch_test_macros.hpp>
#include <array>
#include <vector>

namespace {
using namespace traffic;
using Kind = BaseBoundary::Kind;

// Основная дорога 0 → 1 → 2 → 3 → 4 → 5. Добавляем боковые выезды
// там, где нужен перекрёсток. Узел 6 находится на предыдущей base.
Graph road(std::initializer_list<std::uint32_t> crossings = {}, bool reverse = false) {
    Graph graph;
    for (unsigned i = 0; i < 10; ++i) graph.nodes.push_back({std::to_string(i)});
    const auto link = [&](unsigned a, unsigned b) {
        graph.edges.push_back({std::to_string(a)+"-"+std::to_string(b), a, b, 5.0});
    };
    for (unsigned i = 0; i < 5; ++i) link(i,i+1);
    if (reverse) for (unsigned i = 0; i < 5; ++i) link(i+1,i);
    link(6,0);
    link(7,6);
    for (auto node : crossings) link(node,8);
    return graph;
}

struct Trial {
    std::array<std::uint32_t,6> nodes{0,1,2,3,4,5};
    std::array<std::uint32_t,5> edges{0,1,2,3,4};
    std::array<std::uint32_t,2> moving{6,0};
    BoundaryRequest input{std::span(nodes).first(1),{nodes,edges,0},edges.size(),{}};
    BoundaryChecks checks{
        .can_wait=[](auto) { return true; }, .parking=[](auto) { return true; },
        .opposing=[](auto) { return false; }, .following=[](auto) { return false; },
        .ready=[] { return true; }, .only_followers=[](auto) { return false; },
        .shared_node=[](auto) { return false; }, .rolling_goal=[] { return false; },
        .early_exit=[](const auto&) { return std::optional<GrantWindow::Passage>{}; }};

    BaseBoundary choose(const Graph& graph) const {
        return choose_boundary(GrantWindow(graph,1.),input,checks);
    }
};

TEST_CASE("A boundary respects both the physical prefix and the rest of the route", "[base-boundary]") {
    Trial t;
    SECTION("An open path reaches the goal") {
        const auto result=t.choose(road());
        CHECK(result.edges==5);
        CHECK(result.kind==Kind::Ordinary);
    }
    SECTION("The outgoing reverse edge at the stop is outside the physical prefix") {
        t.input.clear=2;
        t.checks.opposing=[](auto i){ return i==2; };
        CHECK(t.choose(road()).edges==0);
        t.input.order.clears_future=true;
        CHECK(t.choose(road()).edges==0);
        t.checks.opposing=[](auto i){ return i==1; };
        CHECK(t.choose(road()).edges==2);
    }
    SECTION("A denied stop before the crossing shortens the approach") {
        t.checks.parking=[](auto i){ return i!=2; };
        const auto result=t.choose(road({3}));
        CHECK(result.edges==1);
        CHECK(result.first_denied_stop==2);
    }
    SECTION("An occupied exit cannot fall back to the ordinary time window") {
        t.input.order.at_entry=true;
        t.input.clear=1;
        CHECK(t.choose(road({1})).edges==0);
        t.input.clear=2;
        CHECK(t.choose(road({1})).edges==2);
    }
    SECTION("An interior corridor stop cannot replace the denied exit") {
        const auto graph=road({},true);
        const GrantWindow window(graph,1.);
        for (auto i : {1,2,3,4}) REQUIRE(window.inside_corridor(i));
        t.checks.parking=[](auto i){ return i!=5; };
        CHECK(t.choose(graph).edges==0);
        t.checks.parking=[](auto){ return true; };
        CHECK(t.choose(graph).edges==5);
    }
    SECTION("Mismatched or truncated input cannot extend an existing base") {
        t.input.clear=6;
        CHECK(t.choose(road()).edges==0);
        t.input.clear=2;
        t.input.issued=std::span(t.moving).first(1);
        CHECK(t.choose(road()).edges==0);
        t.input.issued={};
        CHECK(t.choose(road()).edges==0);
    }
}

TEST_CASE("A queue protects its exit and permits only an independent approach", "[base-boundary]") {
    Trial t;
    const auto graph=road({1});
    t.input.order.at_entry=true;
    t.input.waiting_for_release=true;
    t.input.at_boundary=true;
    t.input.order.group=BoundaryOrder::Limit{true,4,GrantWindow::PassageEdges{6}};
    SECTION("The winner crosses the whole section or keeps its old base") {
        const auto open=t.choose(graph);
        CHECK(open.edges==4);
        CHECK(open.kind==Kind::GroupExit);
        CHECK(open.shared.to_ulong()==6);
        t.input.clear=3;
        CHECK(t.choose(graph).edges==0);
        t.input.clear=4;
        t.checks.parking=[](auto i){ return i!=4; };
        CHECK(t.choose(graph).edges==0);
    }
    SECTION("The yielding robot can stop only before the contested section") {
        t.input.order.group=BoundaryOrder::Limit{false,1,{}};
        const auto approach=t.choose(graph);
        CHECK(approach.kind==Kind::Staged);
        CHECK(approach.before_conflict==1);
        CHECK(approach.edges==1);
        t.checks.opposing=[](auto i){return i==1;};
        CHECK(t.choose(graph).edges==0);
        t.input.order.group->edges=0;
        CHECK(t.choose(graph).edges==0);
    }
    SECTION("A missing confirmation cannot authorize staging") {
        t.input.order.group=BoundaryOrder::Limit{false,1,{}};
        t.checks.ready=[] { return false; };
        CHECK(t.choose(graph).edges==0);
    }
}

TEST_CASE("Rolling renewal needs the correct State and an approved exit", "[base-boundary]") {
    Trial t;
    t.input.issued=t.moving;
    t.input.order.at_entry=true;
    const auto graph=road({1,6});
    const auto open=t.choose(graph);
    CHECK(open.rolling_checked);
    CHECK(open.rolling());
    CHECK(open.edges==2);
    SECTION("No renewal at an unconfirmed State") {
        t.checks.ready=[] { return false; };
        const auto wait=t.choose(graph);
        CHECK_FALSE(wait.rolling_checked);
        CHECK(wait.edges==0);
    }
    SECTION("An oncoming edge stops rolling renewal") {
        t.checks.opposing=[](auto i){return i==0;};
        CHECK(t.choose(graph).edges==0);
    }
    SECTION("A following request must share the same entrance") {
        t.checks.can_wait=[](auto node){return node!=0;};
        CHECK(t.choose(graph).edges==0);
        t.checks.only_followers=[](auto i){return i==0;};
        CHECK(t.choose(graph).edges==2);
    }
    SECTION("An admitted shared goal requires the whole approach") {
        t.input.path={std::span(t.nodes).first(3),std::span(t.edges).first(2),0};
        t.input.clear=2;
        t.checks.parking=[](auto){return false;};
        CHECK(t.choose(graph).edges==0);
        t.checks.rolling_goal=[] { return true; };
        CHECK(t.choose(graph).kind==Kind::RollingGoal);
        t.input.clear=1;
        CHECK(t.choose(graph).edges==0);
    }
}

TEST_CASE("A checked early exit precedes the through passage", "[base-boundary]") {
    Trial t;
    const auto graph=road({1,3});
    t.input.order.at_entry=true;
    t.input.waiting_for_release=t.input.at_boundary=t.input.allow_through=true;
    t.checks.parking=[](auto i){return i!=2;};
    const auto through=t.choose(graph);
    CHECK(through.kind==Kind::Through);
    CHECK(through.edges==4);
    t.checks.early_exit=[](const BoundaryTest& safe) {
        REQUIRE(safe(4));
        return std::optional{GrantWindow::Passage{4,GrantWindow::PassageEdges{7}}};
    };
    const auto early=t.choose(graph);
    CHECK(early.kind==Kind::Early);
    CHECK(early.edges==4);
    CHECK(early.shared.to_ulong()==7);
    t.input.detour=true;
    CHECK(t.choose(graph).edges==0);
}

TEST_CASE("Only a direct entry uses extra verified space behind the junction", "[base-boundary]") {
    BoundaryOrder order;
    CHECK(order.checked_edges(4,1,7,false)==1);
    order.at_entry=true;
    CHECK(order.checked_edges(4,1,7,false)==3);
    CHECK(order.checked_edges(4,1,7,true)==1);
    CHECK(order.checked_edges(4,1,3,false)==1);
    Trial t;
    t.checks.parking={};
    CHECK(t.choose(road()).edges==0);
}

TEST_CASE("A first approach cannot inherit the following exception from a regular grant",
          "[base-boundary]") {
    Trial t;
    t.input.first_approach=true;
    t.input.clear=1;
    t.checks.can_wait=[](auto) { return false; };
    t.checks.following=[](auto) { return true; };
    const auto graph=road({2});
    CHECK(t.choose(graph).edges==0);
    t.input.allow_following_approach=true;
    CHECK(t.choose(graph).edges==1);
    t.input.detour=true;
    CHECK(t.choose(graph).edges==0);
}
} // namespace
