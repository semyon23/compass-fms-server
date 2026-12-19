#include "traffic/RouteAlternatives.hpp"
#include <catch2/catch_test_macros.hpp>
#include <array>

namespace {
using namespace traffic;
using Id = std::uint32_t;
using Mask = GrantWindow::PassageEdges;

TEST_CASE("A detour starts at the end of base and skips the nearest opposing run",
          "[route-alternatives]") {
    Graph g;
    g.nodes.resize(9);
    auto edge = [&](Id u, Id v, double length = 1) {
        g.edges.push_back({.from=u, .to=v, .length=length});
    };
    for (Id i = 0; i < 6; ++i) edge(i, i + 1);
    edge(1, 2);                    // Второе ребро той же дороги.
    edge(1, 0); edge(0, 6);       // Нельзя возвращаться в уже выданную часть.
    edge(1, 7, 3); edge(7, 6);
    edge(2, 8); edge(8, 6);
    edge(1, 6); g.edges.back().max_speed = 0;
    routing::Router router(g, 1.);
    // Как в MapApi, версия приходит из БД после построения Router.
    g.version = 2;
    ProtectedRoute base{.version=2, .nodes={0,1}, .edges={0}, .reached=0};
    ProtectedRoute plan{.version=2, .nodes={0,1,2,3,4,5,6}, .edges={0,1,2,3,4,5}};
    RouteAlternatives planner;
    auto run = [&](Mask mask, std::size_t budget = RouteAlternatives::limit) {
        const AlternativeRequest q{g, router, base, plan, mask};
        return planner.cycle(std::span(&q, 1), budget);
    };
    SECTION("third shared edge belongs to a later conflict") {
        const auto batch = run(0b1011);
        const auto& paths = batch.results.at(0).paths;
        REQUIRE(paths.size() == 2);
        CHECK(paths[0].nodes == std::vector<Id>{1,2,8,6});
        CHECK(paths[1].nodes == std::vector<Id>{1,7,6});
        CHECK(base.nodes == std::vector<Id>{0,1});
        CHECK(run(0b1011).expanded == 0);
        CHECK(run(0).expanded == 0);
        CHECK(run(0b1011).expanded > 0);  // После снятия запроса считаем заново.
    }
    SECTION("two exclusions yield the same path") {
        REQUIRE(run(0b110).results.at(0).paths.size() == 1);
    }
    SECTION("one shared edge, zero budget, then a different map or prefix") {
        CHECK(run(1, 0).results.at(0).pending);
        REQUIRE(run(1).results.at(0).paths.size() == 1);
        ++g.version;
        CHECK(run(1).results.at(0).paths.empty());
        plan.version = base.version = g.version;
        plan.edges[0] = 4;
        CHECK(run(1).expanded == 0);
    }
    SECTION("changing speed invalidates the geometric result") {
        REQUIRE(run(1).results.at(0).paths.at(0).seconds == 4.);
        router = routing::Router(g, 2.);
        CHECK(run(1).results.at(0).paths.at(0).seconds == 2.);
    }
}

TEST_CASE("A search larger than the cycle budget resumes without a restart",
          "[route-alternatives]") {
    constexpr Id goal = 4'001;
    Graph g;
    g.nodes.resize(goal + 1);
    g.edges.push_back({.from=0, .to=goal, .length=1});
    for (Id i = 0; i < goal; ++i) g.edges.push_back({.from=i, .to=i+1, .length=1});
    routing::Router router(g, 1.);
    const ProtectedRoute base{.nodes={0}};
    const ProtectedRoute plan{.nodes={0,goal}, .edges={0}};
    const AlternativeRequest q{g, router, base, plan, 1};
    RouteAlternatives planner;
    const auto first = planner.cycle(std::span(&q, 1), 10'000);
    CHECK(first.expanded == 4'000);
    CHECK(first.results.at(0).pending);
    CHECK(first.results.at(0).paths.empty());
    const auto next = planner.cycle(std::span(&q, 1));
    CHECK(next.expanded == 2);  // Последняя промежуточная точка и сама цель.
    REQUIRE_FALSE(next.results.at(0).pending);
    CHECK(next.results.at(0).paths.at(0).edges.size() == goal);
}

TEST_CASE("One budget covers the fleet, including new arrivals", "[route-alternatives]") {
    Graph g;
    g.nodes.resize(101);
    std::vector<ProtectedRoute> plans;
    for (Id i = 1; i <= 100; ++i) {
        g.edges.push_back({.from=0, .to=i, .length=1});
        plans.push_back({.nodes={0,i}, .edges={i-1}});
    }
    routing::Router router(g, 1.);
    const ProtectedRoute base{.nodes={0}};
    std::vector<AlternativeRequest> all;
    for (const auto& p : plans) all.push_back({g, router, base, p, 1});
    RouteAlternatives planner;
    // Без прямого ребра каждая цель недостижима. По 100 извлечений на запрос.
    CHECK(planner.cycle(all).expanded == 4'000);
    CHECK(planner.cycle(all).expanded == 4'000);
    const auto last = planner.cycle(all);
    CHECK(last.expanded == 2'000);
    for (const auto& r : last.results) {
        CHECK_FALSE(r.pending);
        CHECK(r.paths.empty());
    }
    CHECK(planner.cycle(all).expanded == 0);

    // Постоянная заявка получает ход и при смене соседа в каждом цикле.
    RouteAlternatives busy;
    for (int i = 0; i < 100; ++i) {
        const std::array pair{all[1 + i % 2], all[0]};
        CHECK(busy.cycle(pair, 1).expanded == 1);
    }
    const auto end = busy.cycle(std::span(all).first(1));
    CHECK(end.expanded <= 1);
}
} // namespace
