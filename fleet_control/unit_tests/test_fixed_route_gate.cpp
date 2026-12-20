#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <array>
#include <numbers>
#include <stdexcept>

#include "traffic/FixedRouteGate.hpp"
#include "traffic/AssignmentTraffic.hpp"
#include "traffic/GrantWait.hpp"
#include "traffic/GrantWindow.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/IntersectionRequests.hpp"
#include "traffic/TrafficPassages.hpp"
namespace {

using namespace traffic;

Graph graph() {
    Graph g;
    g.map_id = "test";
    g.version = 1;

    for (std::uint32_t i = 0; i < 5; ++i) {
        GraphNode n;
        n.id = std::to_string(i);
        g.node_index[n.id] = i;
        g.nodes.push_back(n);
    }

    for (auto [a, b] : {
            std::pair{0, 2}, {2, 3}, {1, 2}, {2, 4}}) {
        GraphEdge e;
        e.from = a;
        e.to = b;
        e.length = 1;
        e.id = std::to_string(g.edges.size());
        g.edges.push_back(e);
    }

    return g;
}

ProtectedRoute route(
    std::string robot,
    std::uint32_t start) {

    return {
        robot, robot + "/s0", "test", 1,
        {start}, {}, 0
    };
}

std::vector<TrafficOccupant> occupants() {
    return {
        {"A", "test", "0", true, true},
        {"B", "test", "1", true, true}
    };
}

} // namespace

TEST_CASE("Leaving a spur must preserve the side exit", "[safe-approach]") {
    // P → X → Y → Z. К X примыкает S. Из S можно уехать в T.
    Graph g;
    g.nodes = {{"P"}, {"X"}, {"Y"}, {"Z"}, {"S"}, {"T"}, {"U"}};
    g.edges = {{"PX", 0, 1, 1}, {"XP", 1, 0, 1}, {"XY", 1, 2, 1}, {"YX", 2, 1, 1},
               {"YZ", 2, 3, 1}, {"ZY", 3, 2, 1}, {"XS", 1, 4, 1}, {"SX", 4, 1, 1},
               {"ST", 4, 5, 1}};
    const auto allowed = [&] {
        return GrantWindow(g, 1.0).exit_from_spur(0, 1, 2, [](auto) { return true; });
    };
    CHECK(allowed());
    SECTION("S has no other exit") { g.edges.pop_back(); }
    SECTION("U can enter from a one-way road") { g.edges.push_back({"UX", 6, 1, 1}); }
    SECTION("P is a through road") { g.edges.push_back({"PU", 0, 6, 1}); }
    SECTION("Y is another junction") { g.edges.push_back({"UY", 6, 2, 1}); }
    CHECK_FALSE(allowed());
}

TEST_CASE("A clear shortcut can replace an older detour before departure", "[departure-route]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"X"}, {"U"}, {"V"}, {"C"}, {"Y"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AX", 0, 1, 2}, {"XC", 1, 4, 2},
               {"AU", 0, 2, 3}, {"UV", 2, 3, 3}, {"VC", 3, 4, 3}, {"CY", 4, 5, 2}};
    // При назначении планировали A–U–V–C. Первый выезд ещё не выдан.
    std::vector held{route("A", 0)};
    ProtectedRoute wanted{"A", "A/s0", "test", 1, {0, 2, 3, 4}, {2, 3, 4}, 0};
    std::vector<TrafficOccupant> robots{{"A", "test", "A", true, true}};
    bool shortcut_expected = true;
    bool original_clear = true;
    bool confirmed = true;
    bool stage = false;
    bool can_wait_at_x = true;
    SECTION("X has been released before leaving A") {}
    SECTION("if the old route is blocked the same shortcut is a regular detour") {
        robots.push_back({"peer", "test", "U", true, false});
        original_clear = false;
    }
    SECTION("another robot still occupies X") {
        robots.push_back({"peer", "test", "X", true, false});
        shortcut_expected = false;
    }
    SECTION("the first movement is already part of base") {
        held[0].nodes.push_back(2);
        held[0].edges.push_back(2);
        held[0].reached = wanted.reached = 1;
        robots[0].node = "U";
        shortcut_expected = false;
    }
    SECTION("equal routing cost keeps the previously selected path") {
        g.edges[0].cost = 5;
        shortcut_expected = false;
    }
    SECTION("a quarter-second advantage keeps the previously selected path") {
        g.edges[0].cost = 4.75;
        shortcut_expected = false;
    }
    SECTION("replacement is unavailable without a confirmed stop") {
        confirmed = shortcut_expected = false;
    }
    SECTION("a shortcut still stops before the first intersection") { stage = true; }
    SECTION("the old approach is available if the shortcut has no usable stop") {
        stage = true;
        can_wait_at_x = shortcut_expected = false;
    }

    routing::Router router(g, 1.0);
    const GrantWindow window(g, 1.0);
    const auto result = FixedRouteGate{}.plan_extension(g, robots, held, wanted,
        [&](std::uint32_t node) { return node != 1 || can_wait_at_x; },
        confirmed ? &router : nullptr, nullptr, false, &window, stage, {}, true);
    REQUIRE(result.granted);
    if (shortcut_expected) {
        REQUIRE(result.detour);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 1, 4});
        CHECK(result.detour->edges == std::vector<std::uint32_t>{0, 1});
        CHECK(result.released_nodes == (stage ? 2 : 3));
        CHECK(result.shorter_tail == original_clear);
    } else {
        CHECK_FALSE(result.detour);
        CHECK(result.released_nodes == (stage ? 3 : wanted.nodes.size()));
    }
    CHECK(result.first_approach == stage);
}

TEST_CASE("A stopped robot can shorten only the remaining part of a detour", "[remaining-detour]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}, {"X"}, {"Y"}, {"D"}, {"C"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AB", 0, 1, 80}, {"BX", 1, 2, 6}, {"XY", 2, 3, 6}, {"YC", 3, 5, 6},
               {"BD", 1, 4, 3}, {"DC", 4, 5, 4}};
    // A–B уже пройден и защищён. Сравниваем 18 с через X и 7 с через D.
    std::vector<ProtectedRoute> held{{"lead", "lead/s0", "test", 1, {0, 1}, {0}, 1}};
    auto wanted = held.front();
    wanted.nodes.insert(wanted.nodes.end(), {2, 3, 5});
    wanted.edges.insert(wanted.edges.end(), {1, 2, 3});
    std::vector<TrafficOccupant> robots{{"lead", "test", "B", true, true}};
    bool recheck = true;
    bool shortcut = true;

    SECTION("the shortcut has opened") {}
    SECTION("the shortcut still belongs to another robot") {
        robots.push_back({"peer", "test", "D", true, false});
        shortcut = false;
    }
    SECTION("the order is still moving through A to B") {
        held[0].reached = wanted.reached = 0;
        robots[0].node = "A";
        robots[0].stationary = false;
        shortcut = false;
    }
    SECTION("the existing remainder is already faster") {
        // D выгоднее только если ошибочно включить в сравнение пройденные 80 с.
        g.edges[4].cost = 20;
        shortcut = false;
    }
    SECTION("an ordinary grant keeps its route") {
        recheck = shortcut = false;
    }

    routing::Router router(g, 1.0);
    const auto grant = FixedRouteGate{}.plan_extension(g, robots, held, wanted,
        [](std::uint32_t) { return true; }, &router, nullptr, false, nullptr, false, {}, recheck);
    REQUIRE(grant.granted);
    if (shortcut) {
        REQUIRE(grant.detour);
        CHECK(grant.detour->nodes == std::vector<std::uint32_t>{1, 4, 5});
        CHECK(grant.detour->edges == std::vector<std::uint32_t>{4, 5});
        CHECK(grant.detour->seconds == 7.0);
        CHECK(grant.shorter_tail);
        CHECK(grant.released_nodes == 4); // Счётчик включает узлы A и B.
    } else {
        CHECK_FALSE(grant.detour);
        CHECK(grant.released_nodes == 5);
    }
    CHECK(held.front().nodes == std::vector<std::uint32_t>{0, 1});
    CHECK(held.front().edges == std::vector<std::uint32_t>{0});
}

TEST_CASE("Grant priority grows only with actual waiting at the same boundary", "[grant-priority]") {
    using namespace std::chrono_literals;
    const GrantWait::Clock::time_point start{};
    const GrantWait::Position at_entrance{2, 1, 4};
    GrantWait waiting, newer;

    waiting.observe(at_entrance, false, start);
    CHECK(waiting.rank(1, start + 5min).wait_ms == 0);

    waiting.observe(at_entrance, true, start + 5min);
    newer.observe(at_entrance, true, start + 5min + 10s);
    CHECK(waiting.rank(1, start + 5min + 11s) > newer.rank(1, start + 5min + 11s));
    CHECK(waiting.rank(1, start + 5min + 11s) < newer.rank(2, start + 5min + 11s));

    // Состояние запроса менялось в ходе проверки. Индекс у робота прежний.
    waiting.observe(at_entrance, false, start + 5min + 20s);
    waiting.observe(at_entrance, true, start + 5min + 21s);
    const auto old_normal = waiting.rank(1, start + 5min + 30s);
    CHECK(old_normal.score == 2);
    CHECK(old_normal.wait_ms == 30'000);
    CHECK(old_normal > GrantWait{}.rank(2, start + 5min + 30s));
    for (const auto offset : {60s, 70s, 80s}) {
        const auto now = start + 5min + offset;
        GrantWait fresh_critical;
        fresh_critical.observe(at_entrance, true, now);
        CHECK(waiting.rank(1, now) > fresh_critical.rank(3, now));
    }

    SECTION("advancing clears the old wait") {
        waiting.observe({2, 1, 5}, false, start + 6min);
        CHECK(waiting.rank(1, start + 6min).wait_ms == 0);
    }
    SECTION("a retry or a new step begins a separate wait") {
        waiting.observe({2, 2, 4}, true, start + 6min);
        CHECK(waiting.rank(1, start + 6min + 2s).wait_ms == 2'000);
        waiting.observe({3, 1, 4}, true, start + 6min + 4s);
        CHECK(waiting.rank(1, start + 6min + 4s).wait_ms == 0);
    }
}

TEST_CASE("A grant ends at a usable stop and protects the exit of a corridor", "[rolling-base]") {
    Graph g;
    g.nodes.resize(7);
    g.edges = {{"AB", 0, 1, 4}, {"BC", 1, 2, 4}, {"CD", 2, 3, 10},
               {"DE", 3, 4, 10}, {"CF", 2, 5, 2}, {"DG", 3, 6, 2},
               {"BA", 1, 0, 4}, {"GE", 6, 4, 6}};
    const GrantWindow window(g, 1.0);
    constexpr std::array nodes{0U, 1U, 2U, 3U, 4U};
    constexpr std::array edges{0U, 1U, 2U, 3U};

    SECTION("budget ends between junctions, so do not claim the far junction D yet") {
        CHECK(window.limit(nodes, edges, 0, [](auto) { return true; }) == 2);
    }
    SECTION("C is needed by a neighbor, so the protected grant reaches the exit at D") {
        CHECK(window.limit(nodes, edges, 0, [](auto node) { return node != 2; }) == 3);
    }
    SECTION("the confirmed safe end remains when no intermediate stop is usable") {
        CHECK(window.limit(nodes, edges, 0, [](auto) { return false; }) == 4);
    }
    SECTION("keep a short grant intact including its destination") {
        CHECK(window.limit(std::span(nodes).first(3), std::span(edges).first(2), 0,
                           [](auto) { return true; }) == 2);
    }
    SECTION("include the remaining time on the issued base in the next grant budget") {
        CHECK(window.limit(std::span(nodes).subspan(2), std::span(edges).subspan(2), 5'000,
                           [](auto) { return true; }) == 1);
    }
    SECTION("pass C when stopping there would close the last exit") {
        CHECK(window.limit(nodes, edges, 0, [](auto) { return true; },
                           [](auto index) { return index != 2; }) == 3);
    }
    SECTION("fall back to C when the end of the clear prefix is unsafe") {
        CHECK(window.limit(std::span(nodes).first(4), std::span(edges).first(3), 0,
                           [](auto) { return true; }, [](auto index) { return index != 3; }) == 2);
    }
    SECTION("keep the old grant if the only available stop would close the exit") {
        const auto remaining_nodes = std::span(nodes).subspan(2, 2);
        const auto remaining_edges = std::span(edges).subspan(2, 1);
        // Индекс относится к отрезку C–D. Запрещаем остановку по ID узла D.
        const auto can_stop = [remaining_nodes](std::size_t index) {
            return remaining_nodes[index] != 3U;
        };
        CHECK(window.limit(remaining_nodes, remaining_edges, 0,
                           [](auto) { return true; }, can_stop) == 0);
    }
}

TEST_CASE("First base uses distinct roads and the last usable approach node", "[first-junction-base]") {
    Graph g;
    g.nodes.resize(8);
    // Маршрут A–B–C–X–D. У B есть обратное и параллельное ребро.
    // Боковая дорога у X может быть только въездом или только выездом.
    g.edges = {{"AB", 0, 1, 1}, {"BC", 1, 2, 1}, {"CX", 2, 3, 1}, {"XD", 3, 4, 1},
               {"BA", 1, 0, 1}, {"BC2", 1, 2, 1}, {"BB", 1, 1, 1}, {"DY", 4, 6, 1},
               {"YZ", 6, 7, 1}, {"PY", 5, 6, 1}};
    if (GENERATE(false, true)) g.edges.push_back({"PX", 5, 3, 1});
    else g.edges.push_back({"XP", 3, 5, 1});
    const GrantWindow window(g, 1.0);
    constexpr std::array path{0U, 1U, 2U, 3U, 4U, 6U};
    const auto all = [](std::size_t) { return true; };
    const auto end = window.approach_end(path);
    REQUIRE(end == 2);
    CHECK(GrantWindow::last_usable_stop(*end, all) == 2);
    CHECK(GrantWindow::last_usable_stop(*end, [](auto i) { return i != 2; }) == 1);
    CHECK(GrantWindow::last_usable_stop(*end, [](auto) { return false; }) == 0);
    CHECK(GrantWindow::last_usable_stop(0, all) == 0);
    CHECK_FALSE(window.approach_end(std::span(path).first(3))); // цель в C
    CHECK_FALSE(window.approach_end(std::span(path).subspan(2))); // старт в C
    CHECK(window.approach_end(std::span(path).first(4)) == 2); // цель в X
    CHECK(window.approach_end(std::span(path).subspan(3)) == 1); // из X до D перед Y
}

TEST_CASE("First movement respects a parked robot and the installed base", "[first-junction-base]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}, {"C"}, {"X"}, {"D"}, {"P"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AB", 0, 1, 1}, {"BC", 1, 2, 1}, {"CX", 2, 3, 1}, {"XD", 3, 4, 1},
               {"BA", 1, 0, 1}, {"CB", 2, 1, 1}, {"XC", 3, 2, 1}, {"PX", 5, 3, 1}};
    const GrantWindow window(g, 1.0);
    ProtectedRoute wanted{"r", "m/s0", "test", 1, {0, 1, 2, 3, 4}, {0, 1, 2, 3}, 0};
    std::array held{ProtectedRoute{"r", "m/s0", "test", 1, {0}, {}, 0}};
    std::vector<TrafficOccupant> fleet{{"r", "test", "A", true, true}};
    const auto yes = [](auto) { return true; };
    const auto plan = [&](const auto& stop) {
        return FixedRouteGate{}.plan_extension(g, fleet, held, wanted, stop, nullptr,
                                               nullptr, false, &window, true);
    };
    SECTION("a free crossing remains in the horizon") {
        const auto grant = plan(yes);
        REQUIRE(grant.granted);
        CHECK(grant.first_approach);
        CHECK(grant.released_nodes == 3);
    }
    SECTION("C is occupied, so B is the last reachable node") {
        fleet.push_back({"peer", "test", "C", true, false});
        const auto grant = plan(yes);
        REQUIRE(grant.granted);
        CHECK(grant.released_nodes == 2);
        CHECK_FALSE(plan([](auto) { return false; }).granted);
    }
    SECTION("later extensions retain their installed prefix") {
        held.front().nodes.push_back(1);
        held.front().edges.push_back(0);
        const auto grant = plan(yes);
        CHECK_FALSE(grant.first_approach);
        CHECK(grant.released_nodes == wanted.nodes.size());
    }
    SECTION("use the crossing on the chosen detour") {
        g.edges.push_back({"AP", 0, 5, 1}); // B занят. Объезд идёт через P к X.
        const GrantWindow detour_window(g, 1.0);
        routing::Router router(g, 1.0);
        fleet.push_back({"peer", "test", "B", true, false});
        const auto grant = FixedRouteGate{}.plan_extension(g, fleet, held, wanted, yes,
            &router, nullptr, false, &detour_window, true);
        REQUIRE(grant.granted);
        REQUIRE(grant.detour);
        CHECK(grant.detour->nodes == std::vector<std::uint32_t>{0, 5, 3, 4});
        CHECK(grant.released_nodes == 2); // A–P выдано. X–D остаётся в horizon.
    }
}

TEST_CASE("A leading robot can leave ahead of a following queue",
          "[following-departure][first-junction-base]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    // P — подход до перекрёстка X. Попутные роботы ждут позади A.
    g.nodes = {{"A", 0, 0}, {"P", 3, 0}, {"X", 6, 0}, {"G", 9, 0},
               {"S", 6, 3}, {"parking", 4.5, 0.4}};
    g.edges = {{"AP", 0, 1, 3}, {"PX", 1, 2, 3}, {"XG", 2, 3, 3},
               {"PA", 1, 0, 3}, {"XP", 2, 1, 3}, {"SX", 4, 2, 3}};
    std::vector<ProtectedRoute> held{route("leader", 0)};
    std::vector<TrafficOccupant> fleet{{"leader", "test", "A", true, true}};
    const ProtectedRoute wanted{"leader", "leader/s0", "test", 1, {0, 1, 2, 3}, {0, 1, 2}, 0};
    const auto followers = GENERATE(1U, 7U, 32U);
    const auto first_follower_edge = static_cast<std::uint32_t>(g.edges.size());
    std::vector<std::vector<std::vector<std::string>>> paths;
    for (unsigned i = 0; i < followers; ++i) {
        const auto id = "follower-" + std::to_string(i);
        const auto start = "start-" + std::to_string(i);
        const auto node = static_cast<std::uint32_t>(g.nodes.size());
        g.nodes.push_back({start, -3.0 - i, 0});
        g.edges.push_back({start + "-A", node, 0, 3.0 + i});
        held.push_back(route(id, node));
        fleet.push_back({id, "test", start, true, true});
        paths.push_back({{start, "A", "P", "X", "G"}});
    }
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    const GrantWindow window(g, 1.0);
    const FixedRouteGate gate;
    bool confirmed = true;
    bool opposing_plan = false;
    const std::vector<std::vector<std::string>> leader{{"A", "P", "X", "G"}};
    const std::vector<std::vector<std::string>> opposing{{"S", "X", "P", "A"}};
    const auto plan = [&] {
        TrafficPassages claims;
        claims.add_active_step(g.map_id, wanted.robot, leader, {0, 0, 1, true});
        for (std::size_t i = 0; i < paths.size(); ++i)
            claims.add_active_step(g.map_id, held[i + 1].robot, paths[i], {0, 0, 1, true});
        if (opposing_plan)
            claims.add_active_step(g.map_id, "opponent", opposing, {0, 0, 1, true});
        return gate.plan_extension(g, fleet, held, wanted,
            [&](auto node) { return claims.can_wait(g.map_id, g.nodes[node].id, wanted.robot); },
            nullptr, nullptr, false, &window, true, [&](auto i) {
                return claims.can_wait_following(g.map_id, g.nodes.at(wanted.nodes[i]).id, wanted.robot,
                    {g.nodes.at(wanted.nodes[i - 1]).id, g.nodes.at(wanted.nodes[i + 1]).id});
            }, false, confirmed);
    };

    SECTION("release the leader first and keep A protected until confirmed progress") {
        const auto grant = plan();
        REQUIRE(grant.granted);
        CHECK(grant.first_approach);
        CHECK(grant.released_nodes == 2); // Выдано A–P. Перекрёсток X остаётся впереди.

        auto following = held[1];
        following.nodes.push_back(0);
        following.edges.push_back(first_follower_edge);
        held[0].nodes.push_back(1);
        held[0].edges.push_back(0);
        CHECK_FALSE(gate.check(g, fleet, held, following).granted);
        held[0].reached = 1;
        fleet[0].node = "P";
        CHECK(gate.check(g, fleet, held, following).granted);
    }
    SECTION("the edge out of the approach is blocked") {
        REQUIRE(plan().granted);
        fleet.push_back({"parked", "test", "X", true, false});
        CHECK_FALSE(plan().granted);
    }
    SECTION("a parked footprint overlaps the edge out of the approach") {
        fleet.front().radius = 0.55;
        fleet.push_back({"parked", "test", "parking", true, false, 0.55});
        CHECK_FALSE(plan().granted);
    }
    SECTION("an opposing base already covers the approach") {
        held.push_back({"opponent", "opponent/s0", "test", 1, {4, 2, 1}, {5, 4}, 0});
        fleet.push_back({"opponent", "test", "S", true, true});
        CHECK_FALSE(plan().granted);
    }
    SECTION("a planned opposing approach is incompatible too") {
        held.push_back(route("opponent", 4));
        fleet.push_back({"opponent", "test", "S", true, true});
        opposing_plan = true;
        CHECK_FALSE(plan().granted);
    }
    SECTION("wait for confirmation of the initial base") {
        confirmed = false;
        CHECK_FALSE(plan().granted);
    }
}

TEST_CASE("Future steps leave the current approaches available", "[future-step-approach]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}, {"C"}, {"P"}, {"Q"}, {"R"}, {"X"}, {"D"}, {"E"}, {"F"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AP", 0, 3, 1}, {"PX", 3, 6, 1}, {"XD", 6, 7, 1},
               {"BQ", 1, 4, 1}, {"QX", 4, 6, 1}, {"XE", 6, 8, 1},
               {"CR", 2, 5, 1}, {"RX", 5, 6, 1}, {"XF", 6, 9, 1},
               {"DX", 7, 6, 1}, {"XQ", 6, 4, 1}, {"QB", 4, 1, 1},
               {"EX", 8, 6, 1}, {"XR", 6, 5, 1}, {"RC", 5, 2, 1},
               {"FX", 9, 6, 1}, {"XP", 6, 3, 1}, {"PA", 3, 0, 1}};

    // У каждого робота свой подход к X. Второй шаг каждого проходит
    // через место ожидания соседа, замыкая цикл P → Q → R → P.
    const std::array<std::vector<std::vector<std::string>>, 3> paths{{
        {{"A", "P", "X", "D"}, {"D", "X", "Q", "B"}},
        {{"B", "Q", "X", "E"}, {"E", "X", "R", "C"}},
        {{"C", "R", "X", "F"}, {"F", "X", "P", "A"}}
    }};
    const std::array wanted{
        ProtectedRoute{"A", "A/s0", "test", 1, {0, 3, 6, 7}, {0, 1, 2}, 0},
        ProtectedRoute{"B", "B/s0", "test", 1, {1, 4, 6, 8}, {3, 4, 5}, 0},
        ProtectedRoute{"C", "C/s0", "test", 1, {2, 5, 6, 9}, {6, 7, 8}, 0}
    };
    const std::array held{route("A", 0), route("B", 1), route("C", 2)};
    std::vector<TrafficOccupant> fleet{{"A", "test", "A", true, true},
                                      {"B", "test", "B", true, true},
                                      {"C", "test", "C", true, true}};
    TrafficPassages passages;
    for (std::size_t i = 0; i < paths.size(); ++i)
        passages.add_active_step(g.map_id, wanted[i].robot, paths[i], {0, 0, 1, true});

    const GrantWindow window(g, 1.0);
    const auto grant = [&](const ProtectedRoute& request) {
        return FixedRouteGate{}.plan_extension(g, fleet, held, request,
            [&](auto node) { return passages.can_wait(g.map_id, g.nodes[node].id, request.robot); },
            nullptr, nullptr, false, &window, true);
    };
    for (const auto& request : wanted) {
        const auto result = grant(request);
        CHECK(result.granted);
        CHECK(result.first_approach);
        CHECK(result.released_nodes == 2); // Старт и подход. X остаётся в horizon.
    }
    CHECK_FALSE(passages.can_wait(g.map_id, "X", "A"));

    // C начал второй шаг и дошёл до X. Пройденный F из проверки выпадает.
    TrafficPassages next;
    next.add_active_step(g.map_id, "C", paths[2], {1, 1, 2, true});
    CHECK(next.can_wait(g.map_id, "F", "A"));
    CHECK_FALSE(next.can_wait(g.map_id, "X", "A", "C"));
    CHECK_FALSE(next.can_wait(g.map_id, "P", "A"));
    CHECK(next.can_wait_following(g.map_id, "P", "A", {"X", "A"}));

    // Физическая занятость P по-прежнему закрывает его для A.
    fleet.push_back({"parked", "test", "P", true, false});
    CHECK_FALSE(grant(wanted[0]).granted);
}

TEST_CASE("A crossing needs an exit before the next independent junction", "[junction-passage]") {
    Graph g;
    g.nodes.resize(9);
    // B–C–X–D–Y–G. Боковые въезды в X и Y односторонние.
    g.edges = {{"BC",0,1,1}, {"CX",1,2,1}, {"XD",2,3,1}, {"DY",3,4,1},
               {"YG",4,5,1}, {"PX",6,2,1}, {"QY",7,4,1}};
    const GrantWindow w(g, 1.0);
    constexpr std::array path{0U,1U,2U,3U,4U,5U};
    const auto p = std::span(path);
    const auto yes = [](auto) { return true; };
    CHECK(w.junction_end(p.first(1), p, 5, true, yes) == 1);          // До C.
    CHECK(w.junction_end(p.first(2), p.subspan(1), 4, true, yes) == 2); // Через X до D.
    CHECK(w.junction_end(p.first(2), p.subspan(1), 1, true, yes) == 0); // Выход занят.
    CHECK(w.junction_end(p.first(2), p.subspan(1), 4, true,
                         [](auto i) { return i != 2; }) == 0); // За Y не ищем.
    CHECK(w.junction_end(p.subspan(2,2), p.subspan(3), 2, true, yes) == 0); // state ещё в X.
    CHECK(w.junction_end(p.subspan(3,1), p.subspan(3), 2, true, yes) == 2); // state уже в D.
    CHECK(w.junction_end(p.first(2), p.subspan(1,2), 1, false, yes) == 0); // Обрезанная выдача.
    CHECK(w.junction_end(p.first(2), p.subspan(1,2), 1, true, yes) == 1);  // Настоящая цель X.
    CHECK_FALSE(w.junction_end(p.first(1), p.first(2), 1, true, yes).has_value());

    auto two_exits = g;
    two_exits.edges[3].to = 8; // Теперь между D и Y есть ещё одна обычная точка T.
    two_exits.edges.push_back({"TY",8,4,1});
    const GrantWindow longer(two_exits, 1.0);
    constexpr std::array via{1U,2U,3U,8U,4U,5U};
    CHECK(longer.junction_end(p.first(2), via, 4, true, [](auto i) { return i != 2; }) == 3);

    // D тоже стал пересечением. Между X, D и Y больше негде ждать.
    g.edges.push_back({"TD",8,3,1});
    const GrantWindow cluster(g, 1.0);
    CHECK(cluster.junction_end(p.first(2), p.subspan(1), 4, true, yes) == 4);
    CHECK(cluster.junction_end(p.first(2), p.subspan(1), 3, true, yes) == 0);
}

TEST_CASE("A rolling leader may cross before its followers turn away",
          "[rolling-followers][rolling-junction]") {
    // Лидеру выдано A–P. Попутные роботы свернут в X или Y. Выход Q нужен лидеру.
    Graph g;
    g.nodes = {{"A"}, {"P"}, {"X"}, {"Y"}, {"Q"}, {"B"}, {"C"}, {"S"}};
    g.edges = {{"AP",0,1,1}, {"PX",1,2,1}, {"XY",2,3,1}, {"YQ",3,4,1},
               {"BA",5,0,1}, {"CA",6,0,1}, {"XS",2,7,1}, {"YS",3,7,1}, {"SX",7,2,1}};
    const GrantWindow window(g, 1);
    constexpr std::array base{0U, 1U};
    constexpr std::array path{1U, 2U, 3U, 4U};
    const std::vector<std::vector<std::string>> lead{{"A","P","X","Y","Q"}};
    const std::vector<std::vector<std::string>> left{{"B","A","P","X","S"}};
    const std::vector<std::vector<std::string>> right{{"C","A","P","X","Y","S"}};
    TrafficPassages claims;
    using Part = TrafficPassages::Part;
    claims.add_active_step("m", "back", left, {0,0,1,true});
    claims.add_active_step("m", "front", lead, {0,0,2,true});
    claims.add_active_step("m", "last", right, {0,0,1,true});
    const auto free = [&](auto i) { return claims.can_wait("m", g.nodes[path[i]].id, "front"); };
    const auto followers = [&](auto i) {
        return claims.only_followers("m", g.nodes[path[i]].id,
            g.nodes[i ? path[i - 1] : base.front()].id, i ? "" : "front");
    };
    const auto grant = [&](std::size_t clear = 3, int opposing = -1, bool park = true) {
        return window.rolling_junction_end(base, path, clear,
            [&](auto i) { return park && i == 3; }, free,
            [&](auto i) { return static_cast<int>(i) == opposing; }, followers);
    };
    REQUIRE_FALSE(free(0));
    REQUIRE_FALSE(free(1));
    REQUIRE(grant() == 3);
    SECTION("protect the exit and all opposing edges") {
        CHECK(grant(2) == 0);
        CHECK(grant(3, -1, false) == 0);
        for (int i = 0; i < 3; ++i) CHECK(grant(3, i) == 0);
        // На выходе даже попутная заявка требует обычной очереди.
        claims.add("m", "Q", "peer", Part::UnreleasedTail, {"Y","S"});
        CHECK(grant() == 0);
    }
    SECTION("a late conflicting claim cannot disappear in a long queue") {
        // Боковой въезд, разворот, конец шага или неподтверждённое направление.
        const auto [from, to] = GENERATE(table<std::string_view, std::string_view>({
            {"S","Y"}, {"P","P"}, {"P",""}, {"",""}}));
        claims.add("m", "X", "peer", Part::UnreleasedTail, {from, to});
        CHECK(grant() == 0);
    }
    SECTION("another base takes precedence") {
        claims.add("m", GENERATE("P", "X", "Y"), "peer", Part::Retained);
        CHECK(grant() == 0);
    }
    SECTION("a following claim never authorizes a partial crossing") {
        // Встречный ждёт на Y–Q. Проезд до X оставит лидера на пути очереди.
        CHECK(window.rolling_junction_end(base, path, 3, [](auto i) { return i == 1; },
            free, [](auto i) { return i == 2; }, followers) == 0);
    }
}

TEST_CASE("The last edge of base can roll into an uncontested junction", "[rolling-junction]") {
    Graph g;
    g.nodes = {{"A"}, {"P"}, {"X"}, {"Q"}, {"Y"}, {"D"}, {"B"}, {"C"}, {"E"}};
    // A, X и Y — перекрёстки. P — подход к X, Q — первый выход из X.
    g.edges = {{"AP",0,1,1}, {"PX",1,2,1}, {"XQ",2,3,1}, {"QY",3,4,1}, {"YD",4,5,1},
               {"BA",6,0,1}, {"CA",7,0,1}, {"BX",6,2,1}, {"EY",8,4,1}};
    const GrantWindow window(g, 1.0);
    constexpr std::array base{0U, 1U};
    constexpr std::array tail{1U, 2U, 3U, 4U, 5U};
    const auto path = std::span(tail);
    const auto safe = [](std::size_t) { return true; };

    TrafficPassages claims;
    std::optional<std::size_t> opposing_edge;
    const auto uncontested = [&](std::size_t i) {
        return claims.can_wait("test", g.nodes[tail[i]].id, "robot") &&
            (i == 0 || opposing_edge != i - 1);
    };

    // Пока робот едет A–P, обычная граница сохраняет base до P.
    REQUIRE(window.junction_end(base, path, 4, true, safe) == 0);

    SECTION("reserve X and its exit while leaving A protected") {
        // Резервируем P–X–Q. Подъезд к Y останется в horizon.
        CHECK(window.rolling_junction_end(base, path, 4, safe, uncontested) == 2);
        CHECK(window.rolling_junction_end(base, path, 2, safe, uncontested) == 2);
        claims.add("test", "Y", "peer", TrafficPassages::Part::UnreleasedTail);
        CHECK(window.rolling_junction_end(base, path, 4, safe, uncontested) == 2);
    }

    SECTION("keep base if X has no usable exit") {
        CHECK(window.rolling_junction_end(base, path, 1, safe, uncontested) == 0);
        CHECK(window.rolling_junction_end(base, path, 4,
            [](auto i) { return i != 2; }, uncontested) == 0);
        CHECK(window.rolling_junction_end(base, path.first(2), 1, safe, uncontested) == 0);
    }

    SECTION("leave the approach to the normal queue when another robot needs it") {
        const auto i = GENERATE(0U, 1U, 2U);
        claims.add("test", g.nodes[path[i]].id, "peer", TrafficPassages::Part::UnreleasedTail);
        CHECK(window.rolling_junction_end(base, path, 4, safe, uncontested) == 0);
    }

    SECTION("leave the approach to the normal queue on an opposing edge") {
        opposing_edge = GENERATE(0U, 1U);
        CHECK(window.rolling_junction_end(base, path, 4, safe, uncontested) == 0);
    }

    SECTION("use the usual rule before entering the previous junction or at the boundary") {
        constexpr std::array longer_base{6U, 0U, 1U};
        const auto reached = std::span(base).last(1);
        CHECK(window.rolling_junction_end(longer_base, path, 4, safe, uncontested) == 0);
        CHECK(window.rolling_junction_end(reached, path, 4, safe, uncontested) == 0);
        CHECK(window.junction_end(reached, path, 4, true, safe) == 2);
    }

    SECTION("keep the limit when another junction remains in the issued base") {
        // Теперь B и A — два перекрёстка в выданном B–A–P. Ждём State из A.
        g.edges.push_back({"CB",7,6,1});
        const GrantWindow two_junctions(g, 1.0);
        constexpr std::array issued{6U, 0U, 1U};
        REQUIRE(two_junctions.is_junction(issued.front()));
        CHECK(two_junctions.rolling_junction_end(issued, path, 4, safe, uncontested) == 0);
    }
}

TEST_CASE("Only ready contenders at a shared junction change order", "[junction-passage]") {
    std::vector<JunctionBid> bids{
        {"map", {{2,20'000},{3,20'000}}, 22'000, {1,0}, true},
        {"other-map", {{3,0}}, 1'000, {1,0}, true},
        {"map", {{3,0}}, 2'000, {1,0}, true},
        {"map", {}, 0, {}, false}};
    CHECK(junction_order(bids) == std::vector<std::size_t>{2,1,0,3});
    // При одинаковом времени проезда выбираем по приоритету, затем по ожиданию.
    bids[0].junctions = {{2,0},{3,0}};
    bids[0].stop_at = 2'000;
    bids[0].rank = {2,0};
    CHECK(junction_order(bids).front() == 0);
    bids[2].rank = {2,5'000};
    CHECK(junction_order(bids).front() == 2);
    // Маршруты 0 и 4 связаны через 2, хотя въезжают с разных сторон.
    bids[2].junctions = {{3,0},{4,0}};
    bids.push_back({"map", {{4,0}}, 2'000, {3,0}, true});
    CHECK(junction_order(bids) == std::vector<std::size_t>{4,1,0,3,2});
    // Семь претендентов сохраняют исходную очередь без перебора перестановок.
    const auto same = bids.front();
    bids.assign(7, same);
    CHECK(junction_order(bids) == std::vector<std::size_t>{0,1,2,3,4,5,6});
}

TEST_CASE("A free exit can pass before a grant reaches a later shared junction", "[queued-exit-before-base]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"F"}, {"J"}, {"A"}, {"X"}, {"G"}, {"P"}, {"S"}, {"D"}, {"C"}, {"T"}, {"B"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"FJ",0,1,1}, {"JA",1,2,10}, {"AX",2,3,10}, {"XG",3,4,1},
               {"PX",5,3,3}, {"XS",3,6,3}, {"SD",6,7,5}, {"CX",8,3,1},
               {"XT",3,9,1}, {"BJ",10,1,1}, {"XP",3,5,3}};
    const GrantWindow window(g, 1.0);
    const FixedRouteGate gate;
    const ProtectedRoute far{"far", "far/s0", "test", 1, {0,1,2,3,4}, {0,1,2,3}, 0};
    const ProtectedRoute exit{"exit", "exit/s0", "test", 1, {5,3,6}, {4,5}, 0};
    const ProtectedRoute third{"third", "third/s0", "test", 1, {8,3,9}, {7,8}, 0};
    std::vector held{route("far", 0), route("exit", 5)};
    std::vector<TrafficOccupant> fleet{{"far", "test", "F", true, true},
                                      {"exit", "test", "P", true, true},
                                      {"parked", "test", "D", true, false}};
    const auto bid = [&](const ProtectedRoute& grant, GrantRank rank) {
        return junction_bid(window, g.map_id, {grant.nodes, grant.edges, 0}, rank, true);
    };
    const auto order = [&](bool with_third = false) {
        std::vector bids{bid(far, {2,0})};
        if (gate.check(g, fleet, held, exit).granted) bids.push_back(bid(exit, {1,0}));
        if (with_third && gate.check(g, fleet, held, third).granted) bids.push_back(bid(third, {1,0}));
        return junction_order(bids);
    };

    REQUIRE(window.single_access(5) == 3);
    REQUIRE(gate.check(g, fleet, held, far).granted);
    SECTION("let the ready robot leave P even though its final destination is blocked") {
        auto full = exit;
        full.nodes.push_back(7);
        full.edges.push_back(6);
        CHECK_FALSE(gate.check(g, fleet, held, full).granted);
        const auto grant = gate.plan_extension(g, fleet, held, full,
            [](auto node) { return node == 6; }, nullptr, nullptr, false, &window, true,
            [](auto) { return false; });
        REQUIRE(grant.granted);
        REQUIRE(grant.released_nodes == 3); // P → X → S.
        CHECK(order() == std::vector<std::size_t>{1,0});

        // Проигравший может получить подход до X, пока за выезжающим
        // сохраняется base через X. На X он заедет только после State из S.
        held[1] = exit;
        auto approach = far;
        approach.nodes.resize(3);
        approach.edges.resize(2);
        CHECK(gate.check(g, fleet, held, approach).granted);
        CHECK_FALSE(gate.check(g, fleet, held, far).granted);
        held[1].reached = 1;
        fleet[1].node = "X";
        CHECK_FALSE(gate.check(g, fleet, held, far).granted);
        held[1].reached = 2;
        fleet[1].node = "S";
        CHECK(gate.check(g, fleet, held, far).granted);
    }

    SECTION("do not prefer a short exit with an occupied stop") {
        fleet.back().node = "S";
        CHECK_FALSE(gate.check(g, fleet, held, exit).granted);
        CHECK(order() == std::vector<std::size_t>{0});
    }
    SECTION("include a third ready robot already at its approach") {
        held.push_back(route("third", 8));
        fleet.push_back({"third", "test", "C", true, true});
        REQUIRE(gate.check(g, fleet, held, third).granted);
        CHECK(order(true).front() == 2);
        held.back() = third; // Третий уже получил X. Повторяем проверку резерва.
        CHECK_FALSE(gate.check(g, fleet, held, exit).granted);
        CHECK_FALSE(gate.check(g, fleet, held, far).granted);
    }
    SECTION("keep a grant that already includes X") {
        held.front() = far;
        CHECK_FALSE(gate.check(g, fleet, held, exit).granted);
        CHECK(order() == std::vector<std::size_t>{0});
    }
}

TEST_CASE("A blocked later junction does not hide a free exit", "[junction-passage]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"C"},{"X"},{"D"},{"Y"},{"G"},{"P"},{"Q"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"CX",0,1,1},{"XD",1,2,1},{"DY",2,3,1},{"YG",3,4,1},
               {"DX",2,1,1},{"YD",3,2,1},{"PX",5,1,1},{"QY",6,3,1}};
    const GrantWindow w(g, 1.0);
    const std::array held{route("A",0)};
    const ProtectedRoute wanted{"A","A/s0","test",1,{0,1,2,3,4},{0,1,2,3},0};
    const std::vector<TrafficOccupant> fleet{{"A","test","C",true,true},{"peer","test","Y",true,false}};
    const auto grant = FixedRouteGate{}.plan_extension(g, fleet, held, wanted,
        [](auto) { return true; }, nullptr, nullptr, false, &w, true, [](auto) { return false; });
    REQUIRE(grant.granted);
    CHECK(grant.released_nodes == 3); // C–X–D, хотя Y занят.
}

TEST_CASE("A group can share a future exit only in one direction", "[junction-passage]") {
    TrafficPassages paths;
    using Part = TrafficPassages::Part;
    for (auto robot : {"A","B","C","D"})
        paths.add("map","exit",robot,Part::UnreleasedTail,{"X","Y"});
    CHECK(paths.can_wait_following("map","exit","A",{"X","Y"}));
    CHECK_FALSE(paths.can_wait("map","exit","A"));
    CHECK_FALSE(paths.can_wait_following("map","exit","A",{"Y","X"}));
    if (GENERATE(false,true)) paths.add("map","exit","E",Part::Retained);
    else paths.add("map","exit","E",Part::UnreleasedTail,{"Y","X"});
    CHECK_FALSE(paths.can_wait_following("map","exit","A",{"X","Y"}));
}

TEST_CASE("Grant renewal includes position on the issued edge", "[rolling-base]") {
    Graph g;
    g.edges = {{"AB", 0, 1, 12}, {"BC", 1, 2, 2}};
    g.nodes.resize(3);
    const GrantWindow window(g, 1.0);
    constexpr std::array issued{0U, 1U};
    const ForecastProgress approaching{0, 0.25, 0, 2};
    const ForecastProgress before_center{0, 1, 700, 2};

    // На середине выданного пути продление пока не нужно.
    CHECK(window.remaining_time(issued, ForecastProgress{0, 0.5, 0, 2}) > GrantWindow::renew_before);
    // Осталось 3 секунды на текущем ребре и 2 на следующем.
    CHECK(window.remaining_time(issued, approaching) == GrantWindow::renew_before);
    // При раннем lastNodeId ещё надо доехать до центра входящего узла.
    CHECK(window.remaining_time(std::span(issued).last(1), before_center) == 2'700);
}

TEST_CASE("A moving robot can renew from the last released edge without asking", "[last-edge-base]") {
    Graph g;
    g.nodes.resize(3);
    g.edges = {{"AB", 0, 1, 4}, {"BC", 1, 2, 12}, {"BC-short", 1, 2, 1}};
    const GrantWindow window(g, 1.0);
    constexpr std::array issued{0U, 1U};
    const auto edges = std::span(issued);

    // B подтверждён в state. Для бюджета считаем всё ребро B–C.
    CHECK(window.state_renewal_time(edges.last(1), false) == 12'000);

    // Длинный остаток требует явного запроса. Для короткого остатка
    // достаточно обычного State, даже если впереди два ребра.
    CHECK_FALSE(window.state_renewal_time(edges, false));
    CHECK(window.state_renewal_time(edges, true) == 16'000);
    constexpr std::array short_approach{0U, 2U};
    CHECK(window.state_renewal_time(short_approach, false) == GrantWindow::renew_before);

    // Робот у границы обрабатывается обычной веткой продления из остановки.
    CHECK_FALSE(window.state_renewal_time(edges.last(0), false));
    CHECK_FALSE(window.state_renewal_time(edges.last(0), true));
}

TEST_CASE("A robot gets to clear the crossing before the other robot arrives", "[intersection-order]") {
    Graph graph;
    graph.nodes.resize(5);
    // A–X–B and C–X–D have just one junction in common: X.
    graph.edges = {{"AX", 0, 1, 25}, {"XB", 1, 2, 4}, {"CX", 3, 1, 4},
                   {"XD", 1, 4, 5}, {"XA", 1, 0, 25}, {"XC", 1, 3, 4}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array far_nodes{0U, 1U, 2U};
    constexpr std::array far_edges{0U, 1U};
    constexpr std::array near_nodes{3U, 1U, 4U};
    constexpr std::array near_edges{2U, 3U};
    const IntersectionApproach far{far_nodes, far_edges, 0};
    const IntersectionApproach near{near_nodes, near_edges, 4'000};

    SECTION("allow time for the approaching robot to reach the waiting point after X") {
        const auto order = window.intersection_order(far, near, [](auto index) { return index == 2; });
        REQUIRE(order);
        CHECK(order->junction_index == 1);
        CHECK(order->stop_index == 2);
        CHECK(order->arrival == 25'000);
        CHECK(order->clearance == 13'000);
    }
    SECTION("preserve order if the robot can only stop on the crossing") {
        CHECK_FALSE(window.intersection_order(far, near, [](auto index) { return index == 1; }));
    }
    SECTION("preserve order when there is too little time to clear the junction") {
        const IntersectionApproach delayed{near_nodes, near_edges, 14'000};
        CHECK_FALSE(window.intersection_order(far, delayed, [](auto) { return true; }));
    }
    SECTION("leave two shared nodes to the ordinary traffic gate") {
        CHECK_FALSE(window.intersection_order(far, far, [](auto) { return true; }));
    }
}

TEST_CASE("Crossing requests are counted by map and junction", "[intersection-order]") {
    constexpr std::size_t amr01 = 0, amr02 = 1, amr04 = 2, other_map = 3;
    IntersectionRequests requests;
    requests.add("warehouse", "n019", amr01);
    requests.add("warehouse", "n006", amr01);
    requests.add("warehouse", "n019", amr02);
    requests.add("warehouse", "n006", amr04);
    requests.add("warehouse", "n006", amr04); // Маршрут может повторить узел.
    requests.add("other", "n006", other_map);
    const auto waiting = [](auto) { return true; };

    CHECK(requests.sole_peer("warehouse", "n019", amr01, waiting) == amr02);
    CHECK(requests.sole_peer("warehouse", "n006", amr01, waiting) == amr04);

    // Три реальных претендента на один узел возвращают штатную очередь.
    requests.add("warehouse", "n006", amr02);
    CHECK_FALSE(requests.sole_peer("warehouse", "n006", amr01, waiting));

    // После выдачи в этом же проходе заявка уже учтена жёстким резервом.
    const auto without_grant = [&](auto candidate) { return candidate != amr02; };
    CHECK(requests.sole_peer("warehouse", "n006", amr01, without_grant) == amr04);
}

TEST_CASE("Opposing routes clear the entire common section", "[opposing-passage]") {
    Graph graph;
    graph.nodes.resize(7);
    // A–L–M–R–Z и C–R–M–L–Y. Пересечение маршрутов — весь отрезок L–M–R.
    graph.edges = {{"AL", 0, 1, 25}, {"LM", 1, 2, 3}, {"MR", 2, 3, 3}, {"RZ", 3, 4, 4},
                   {"CR", 5, 3, 7}, {"RM", 3, 2, 3}, {"ML", 2, 1, 3}, {"LY", 1, 6, 5},
                   {"LZ", 1, 4, 10}, {"CL", 5, 1, 7}, {"RY", 3, 6, 10}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array first_nodes{0U, 1U, 2U, 3U, 4U};
    constexpr std::array first_edges{0U, 1U, 2U, 3U};
    constexpr std::array peer_nodes{5U, 3U, 2U, 1U, 6U};
    constexpr std::array peer_edges{4U, 5U, 6U, 7U};
    const IntersectionApproach first{first_nodes, first_edges, 0};
    const IntersectionApproach peer{peer_nodes, peer_edges, 5'000};

    SECTION("the estimate includes travel past the far end of the section") {
        const auto order = window.intersection_order(first, peer, [](std::size_t index) { return index == 4; });
        REQUIRE(order);
        CHECK(order->junction_index == 1);
        CHECK(order->last_shared_index == 3);
        CHECK(order->stop_index == 4);
        CHECK(order->clearance == 23'000);
        const auto waits = window.intersection_wait(first, *order, 0, peer.to_boundary, {});
        CHECK(waits.keep_order == 30'000);
        CHECK(waits.give_way == 23'000);
    }

    SECTION("a stop on L is still inside the common section") {
        CHECK_FALSE(window.intersection_order(first, peer, [](std::size_t index) { return index == 3; }));
    }

    SECTION("both directions need a usable exit for comparison") {
        CHECK_FALSE(window.intersection_order(first, peer, [](std::size_t) { return false; }));
        const IntersectionApproach without_exit{std::span(peer_nodes).first(4),
                                                std::span(peer_edges).first(3), 5'000};
        CHECK_FALSE(window.intersection_order(first, without_exit, [](std::size_t) { return true; }));
        const IntersectionApproach first_stops_at_r{std::span(first_nodes).first(4),
                                                   std::span(first_edges).first(3), 0};
        CHECK_FALSE(window.intersection_order(first_stops_at_r, peer, [](std::size_t) { return true; }));
    }

    SECTION("same direction and a second separate crossing stay outside this comparison") {
        constexpr std::array same_direction{5U, 1U, 2U, 3U, 6U};
        constexpr std::array same_direction_edges{9U, 1U, 2U, 10U};
        CHECK_FALSE(window.intersection_order(first, {same_direction, same_direction_edges, 5'000},
                                              [](std::size_t) { return true; }));
        constexpr std::array two_crossings{5U, 3U, 2U, 1U, 4U};
        constexpr std::array two_crossing_edges{4U, 5U, 6U, 8U};
        CHECK_FALSE(window.intersection_order(first, {two_crossings, two_crossing_edges, 5'000},
                                              [](std::size_t) { return true; }));
    }
}

TEST_CASE("A grant clears the route only with time to spare before the future step", "[opposing-passage]") {
    Graph graph;
    graph.nodes.resize(4);
    graph.edges = {{"AL", 0, 1, 3}, {"LM", 1, 2, 4}, {"MR", 2, 3, 5}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array edges{0U, 1U, 2U};

    // Проверяем время до конца всей выдачи, включая вход и выезд.
    CHECK(window.clears_before_arrival(edges, 25'000));
    CHECK(window.clears_before_arrival(edges, 15'000));
    CHECK_FALSE(window.clears_before_arrival(edges, 14'999));
    CHECK_FALSE(window.clears_before_arrival(edges, 5'000));
    CHECK_FALSE(window.clears_before_arrival({}, 25'000));
}

TEST_CASE("Crossing order compares the waits of connected robots", "[intersection-order]") {
    Graph graph;
    graph.nodes.resize(4);
    // У A 35 секунд до X и ещё 4 до первого узла за ним.
    graph.edges = {{"AW", 0, 1, 16}, {"WX", 1, 2, 19}, {"XZ", 2, 3, 4}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array nodes{0U, 1U, 2U, 3U};
    constexpr std::array edges{0U, 1U, 2U};
    const IntersectionApproach lead{nodes, edges, 0};
    // D через 9 секунд придёт к границе base, через 21 — освободит X.
    const IntersectionOrder order{2, 2, 2, 35'000, 21'000};

    SECTION("the nearer robot goes first when only A has to wait") {
        const auto waits = window.intersection_wait(lead, order, 0, 9'000, {});
        CHECK(waits.keep_order == 30'000);
        CHECK(waits.give_way == 21'000);
    }
    SECTION("the third robot also has to wait for A to clear W") {
        constexpr std::array dependents{IntersectionDependency{12'000, 35'000}};
        const auto waits = window.intersection_wait(lead, order, 0, 9'000, dependents);
        CHECK(waits.keep_order == 30'000);
        CHECK(waits.give_way == 42'000);
    }
    SECTION("a late arrival pays only the part of the delay that it observes") {
        constexpr std::array dependents{IntersectionDependency{52'000, 35'000}};
        const auto waits = window.intersection_wait(lead, order, 0, 9'000, dependents);
        CHECK(waits.give_way == 25'000);
    }
    SECTION("A uses the available approach instead of spending all 21 seconds stopped") {
        constexpr std::array dependents{IntersectionDependency{12'000, 35'000}};
        const auto waits = window.intersection_wait(lead, order, 1, 9'000, dependents);
        CHECK(waits.keep_order == 30'000);
        CHECK(waits.give_way == 10'000);
    }
}

TEST_CASE("A detour removes only the abandoned claim on the crossing exit", "[intersection-order]") {
    using Part = TrafficPassages::Part;
    TrafficPassages passages;
    passages.add("warehouse", "n005", "amr-04", Part::UnreleasedTail);
    passages.add("warehouse", "n005", "amr-01", Part::UnreleasedTail);

    // Пока действует старый путь AMR 01, ждать на его проезде нельзя.
    CHECK_FALSE(passages.can_wait("warehouse", "n005", "amr-04"));
    // Объезд AMR 01 проходит мимо n005. Заявка самого AMR 04 остановке не мешает.
    CHECK(passages.can_wait("warehouse", "n005", "amr-04", "amr-01"));

    SECTION("a repeated node of the same robot still counts as one claim") {
        passages.add("warehouse", "n005", "amr-01", Part::UnreleasedTail);
        passages.add("warehouse", "n005", "amr-04", Part::Retained);
        CHECK(passages.can_wait("warehouse", "n005", "amr-04", "amr-01"));
    }
    SECTION("the same robot still holds an issued node") {
        passages.add("warehouse", "n005", "amr-01", Part::Retained);
        passages.add("warehouse", "n005", "amr-01", Part::UnreleasedTail);
        CHECK_FALSE(passages.can_wait("warehouse", "n005", "amr-04", "amr-01"));
    }
    SECTION("an exit still needed by a third robot cannot be used for waiting") {
        passages.add("warehouse", "n005", "amr-02", Part::UnreleasedTail);
        CHECK_FALSE(passages.can_wait("warehouse", "n005", "amr-04", "amr-01"));
        CHECK_FALSE(passages.can_wait("warehouse", "n005", "amr-02", "amr-01"));
    }
    SECTION("routes from another map do not affect the exit") {
        passages.add("other", "n005", "amr-02", Part::Retained);
        CHECK(passages.can_wait("warehouse", "n005", "amr-04", "amr-01"));
        CHECK_FALSE(passages.can_wait("other", "n005", "amr-04", "amr-01"));
    }
}

TEST_CASE("Following uses the prefix already cleared by the leader", "[following-passage]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}, {"X"}, {"K"}, {"G"}, {"Y"}, {"E"}, {"Z"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AB", 0, 1, 4}, {"BX", 1, 2, 4}, {"XK", 2, 3, 4}, {"KG", 3, 4, 4},
               {"EB", 6, 1, 4}, {"XY", 2, 5, 2}, {"KZ", 3, 7, 4}, {"XB", 2, 1, 4},
               {"KX", 3, 2, 4}, {"ZK", 7, 3, 4}};
    const GrantWindow window(g, 1.0);
    const FixedRouteGate gate;
    const ProtectedRoute wanted{"A", "A/s0", "test", 1, {0, 1, 2, 3, 4}, {0, 1, 2, 3}, 0};
    std::vector held{route("A", 0),
        ProtectedRoute{"D", "D/s0", "test", 1, {1, 2, 3, 7}, {1, 2, 6}, 2}};
    std::vector<TrafficOccupant> fleet{{"A", "test", "A", true, true},
                                      {"D", "test", "K", false, true}};
    using Part = TrafficPassages::Part;
    TrafficPassages passages;
    passages.add("test", "B", "E", Part::UnreleasedTail, {"E", "X"});
    passages.add("test", "X", "E", Part::UnreleasedTail, {"B", "K"});
    const auto plan = [&] {
        return gate.plan_extension(g, fleet, held, wanted,
            [&](auto node) { return passages.can_wait("test", g.nodes[node].id, "A"); },
            nullptr, nullptr, false, &window);
    };
    const auto follow = [&] {
        return gate.following_approach(plan(), wanted, held[0], held, window, [&](auto i) {
            return passages.can_wait_following("test", g.nodes[wanted.nodes[i]].id, "A",
                {g.nodes[wanted.nodes[i - 1]].id, g.nodes[wanted.nodes[i + 1]].id});
        });
    };

    SECTION("same direction permits X past the merge at B, while K is retained") {
        const auto denied = plan();
        REQUIRE_FALSE(denied.granted);
        CHECK(denied.free_nodes == 3);
        CHECK_FALSE(passages.can_wait_following("test", "B", "A", {"A", "X"}));
        CHECK(follow() == 2);
        fleet[1].stationary = true;
        // Пауза без продвижения сохраняет ту же границу.
        CHECK(follow() == 2);
        CHECK_FALSE(gate.check(g, fleet, held, wanted).granted);
        held[1].reached = 3;
        fleet[1].node = "Z";
        CHECK(gate.check(g, fleet, held, wanted).granted);
    }
    SECTION("an unchanged report at X leaves only the merge available") {
        held[1].reached = 1;
        fleet[1].node = "X";
        CHECK(follow() == 0);
    }
    SECTION("a robot that reached K from another branch is not a leader") {
        held[1].nodes = {7, 3};
        held[1].edges = {9};
        held[1].reached = 1;
        REQUIRE(plan().free_nodes == 3);
        CHECK(follow() == 0);
    }
    SECTION("opposite and crossing claims keep X available to others") {
        const TrafficPassages::Direction direction = GENERATE(
            (TrafficPassages::Direction{"K", "B"}), (TrafficPassages::Direction{"B", "Y"}));
        passages.add("test", "X", "F", Part::UnreleasedTail, direction);
        CHECK(follow() == 0);
    }
    SECTION("an issued claim from the same robot is retained") {
        passages.add("test", "X", "E", Part::Retained);
        CHECK(follow() == 0);
    }
    SECTION("two different visits of the same peer cannot imply a direction") {
        passages.add("test", "X", "E", Part::UnreleasedTail, {"Y", "B"});
        CHECK(follow() == 0);
    }
}

TEST_CASE("A bidirectional corridor is granted through its exit", "[corridor-exit]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"S"}, {"A"}, {"B"}, {"C"}, {"D"}, {"G"}, {"Y"}, {"E"}, {"F"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i)
        g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"SA", 0, 1, 1}, {"AB", 1, 2, 6}, {"BC", 2, 3, 6},
               {"CD", 3, 4, 7}, {"DG", 4, 5, 2}, {"DY", 4, 6, 3},
               {"AE", 1, 7, 2}, {"EF", 7, 8, 2}, {"AS", 1, 0, 1},
               {"BA", 2, 1, 6}, {"CB", 3, 2, 6}, {"DC", 4, 3, 7},
               {"GD", 5, 4, 2}, {"YD", 6, 4, 3}, {"EA", 7, 1, 2}, {"FE", 8, 7, 2}};
    const ProtectedRoute wanted{"lead", "lead/s0", "test", 1, {0, 1, 2, 3, 4, 5}, {0, 1, 2, 3, 4}, 0};
    std::vector held{route("lead", 0)};
    std::vector<TrafficOccupant> robots{{"lead", "test", "S", true, true},
                                       {"crossing", "test", "D", true, false}};
    const FixedRouteGate gate;
    const auto can_wait = [](std::uint32_t) { return true; };
    const auto plan = [&](const ProtectedRoute& request) {
        const GrantWindow window(g, 1.0);
        return gate.plan_extension(g, robots, held, request, can_wait, nullptr, nullptr, false, &window);
    };

    SECTION("an occupied exit stops the grant at the entrance") {
        const auto first = plan(wanted);
        REQUIRE(first.granted);
        CHECK(first.released_nodes == 2); // S–A, ни B, ни C не выданы.
    }

    SECTION("opening the exit admits the entire corridor despite the grant target") {
        auto next = wanted;
        held[0].nodes.push_back(1);
        held[0].edges.push_back(0);
        held[0].reached = next.reached = 1;
        robots[0].node = "A";
        const auto blocked = plan(next);
        CHECK_FALSE(blocked.granted);
        CHECK(blocked.released_nodes == 2);

        robots[1].node = "Y";
        const auto open = plan(next);
        REQUIRE(open.granted);
        CHECK(open.released_nodes == next.nodes.size());
        const GrantWindow window(g, 1.0);
        CHECK(window.limit(std::span(next.nodes).subspan(1),
                           std::span(next.edges).subspan(1), 0, can_wait) == 3);
        // A–B–C–D занимает 19 секунд и выдаётся до D целиком.
    }

    SECTION("a rival waits, but movement on the independent branch is admitted") {
        held[0] = wanted;
        held[0].nodes.pop_back();
        held[0].edges.pop_back();
        held.push_back(route("crossing", 6));
        held.push_back(route("side", 7));
        robots[1] = {"crossing", "test", "Y", true, true};
        robots.push_back({"side", "test", "E", true, true});

        const ProtectedRoute reverse{"crossing", "crossing/s0", "test", 1,
                                     {6, 4, 3, 2, 1, 0}, {13, 11, 10, 9, 8}, 0};
        const auto blocked = plan(reverse);
        CHECK_FALSE(blocked.granted);
        CHECK(blocked.released_nodes == 1);
        const ProtectedRoute side{"side", "side/s0", "test", 1, {7, 8}, {7}, 0};
        CHECK(plan(side).granted);
    }

    SECTION("a one-way through route uses the regular approach rule") {
        g.edges[9] = {"YS", 6, 0, 3};  // B–A отсутствует.
        g.edges[10] = {"YG", 6, 5, 3}; // C–B отсутствует.
        const auto one_way = plan(wanted);
        REQUIRE(one_way.granted);
        CHECK(one_way.released_nodes == 4); // Обычный подъезд S–A–B–C.
    }

    SECTION("a partial detour cannot stop inside the same corridor") {
        g.edges.push_back({"EG", 7, 5, 16});
        held[0] = route("lead", 1);
        robots[0].node = "A";
        robots.push_back({"parked", "test", "E", true, false});
        const ProtectedRoute direct{"lead", "lead/s0", "test", 1, {1, 7, 5}, {6, 16}, 0};
        routing::Router router(g, 1.0);
        const auto unguarded = gate.plan_extension(g, robots, held, direct, can_wait, &router);
        REQUIRE(unguarded.detour);
        CHECK(unguarded.released_nodes == 3); // Прежний подход A–B–C при занятом D.

        const GrantWindow window(g, 1.0);
        const auto protected_exit = gate.plan_extension(
            g, robots, held, direct, can_wait, &router, nullptr, false, &window);
        CHECK_FALSE(protected_exit.granted);
        CHECK_FALSE(protected_exit.detour);
        CHECK(protected_exit.released_nodes == 1);
    }
}

TEST_CASE("A free corridor approach uses the crossing owner's confirmed exit", "[corridor-approach]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"S"}, {"A"}, {"B"}, {"C"}, {"X"}, {"G"}, {"P"}, {"Y"}, {"H"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i)
        g.node_index.emplace(g.nodes[i].id, i);
    // S–A–B–C–X–G. Между A и X нет боковых выездов.
    // Второй робот может освободить X через Y или ехать обратно через C.
    g.edges = {{"SA", 0, 1, 2}, {"AB", 1, 2, 4}, {"BC", 2, 3, 12}, {"CX", 3, 4, 4},
               {"XG", 4, 5, 4}, {"PX", 6, 4, 7}, {"XY", 4, 7, 3}, {"AH", 1, 8, 2},
               {"AS", 1, 0, 2}, {"BA", 2, 1, 4}, {"CB", 3, 2, 12}, {"XC", 4, 3, 4},
               {"GX", 5, 4, 4}, {"XP", 4, 6, 7}, {"YX", 7, 4, 3}, {"HA", 8, 1, 2}};
    const std::array robots{TrafficOccupant{"lead", "test", "S", true, true},
                            TrafficOccupant{"owner", "test", "P", false, true}};
    auto wanted = route("lead", 0);
    wanted.nodes = {0, 1, 2, 3, 4, 5};
    wanted.edges = {0, 1, 2, 3, 4};
    const auto held_side = ProtectedRoute{"owner", "owner/s0", "test", 1, {6, 4, 7}, {5, 6}, 0};
    std::array held{route("lead", 0), held_side};
    const TimedDetourPlanner planner(g, 1.0);
    const FixedRouteGate gate;
    std::optional<ForecastProgress> motion = ForecastProgress{DetourTiming::now, 0.5, 0, 2};
    bool fresh = true;
    std::optional<std::uint32_t> required_by_peer;
    const auto can_wait = [&](std::uint32_t node) { return required_by_peer != node; };
    const DetourTiming timing{planner, [&](const ProtectedRoute&) { return DetourObservation{fresh, motion}; }, {}};
    const auto plan = [&] {
        return gate.plan_extension(g, robots, held, wanted, can_wait, nullptr, &timing, false,
                                   &planner.grant_window);
    };

    SECTION("admit the free approach and keep the crossing protected until the owner clears it") {
        const auto first = plan();
        REQUIRE(first.granted);
        CHECK(first.released_nodes == 4); // До C, X остаётся под резервом второго робота.
        CHECK_FALSE(gate.check(g, robots, held, wanted).granted);

        // Если окно сперва выдало A, на ходу можно продлить от A до C.
        held[0].nodes = {0, 1};
        held[0].edges = {0};
        const auto rolling = plan();
        REQUIRE(rolling.granted);
        REQUIRE(rolling.released_nodes == 4);
        CHECK(planner.grant_window.limit(std::span(wanted.nodes).subspan(1, 3),
                                         std::span(wanted.edges).subspan(1, 2), 1'000, can_wait) == 2);

        held[0].nodes = {0, 1, 2, 3};
        held[0].edges = {0, 1, 2};
        held[0].reached = wanted.reached = 3;
        CHECK_FALSE(plan().granted);
        held[1].reached = 2;  // Телеметрия подтверждает Y за перекрёстком.
        CHECK(plan().released_nodes == wanted.nodes.size());
    }

    SECTION("keep the entrance if the only confirmed edge reaches the crossing") {
        motion->confirmed_edges = 1;
        CHECK(plan().released_nodes == 2);
    }

    SECTION("keep the entrance if there is no fresh evidence for the exit") {
        fresh = false;
        CHECK(plan().released_nodes == 2);
    }

    SECTION("keep the entrance while another request needs the corridor") {
        required_by_peer = 2; // Заявка проходит через B, даже если C пока свободен.
        CHECK(plan().released_nodes == 2);
    }

    SECTION("keep the entrance while the holder is parked on the crossing") {
        held[1].nodes = {6, 4};
        held[1].edges = {5};
        held[1].reached = 1;
        motion.reset();
        CHECK(plan().released_nodes == 2);
    }

    SECTION("stay before the corridor when the owner exits through it") {
        held[1].nodes = {6, 4, 3, 2, 1, 8};
        held[1].edges = {5, 11, 10, 9, 7};
        motion->confirmed_edges = 5;
        const auto blocked = plan();
        CHECK_FALSE(blocked.granted);
        CHECK(blocked.released_nodes == 1);  // Разрешение соседа включает и A.
    }
}

TEST_CASE(
    "fixed traffic: crossing waits then clears on indexed progress",
    "[traffic-live]") {

    auto g = graph();
    FixedRouteGate gate;

    auto a = route("A", 0);
    auto b = route("B", 1);

    auto want_a = a;
    want_a.nodes = {0, 2, 3};
    want_a.edges = {0, 1};

    auto want_b = b;
    want_b.nodes = {1, 2, 4};
    want_b.edges = {2, 3};

    auto robots = occupants();
    std::vector<ProtectedRoute> held = {a, b};

    REQUIRE(gate.check(g, robots, held, want_a).granted);

    held[0] = want_a;
    CHECK_FALSE(gate.check(g, robots, held, want_b).granted);

    // A достиг пересечения — B ещё ждёт.
    held[0].reached = 1;
    CHECK_FALSE(gate.check(g, robots, held, want_b).granted);

    // A подтвердил следующий узел — пересечение свободно.
    held[0].reached = 2;
    CHECK(gate.check(g, robots, held, want_b).granted);
}

TEST_CASE(
    "fixed traffic: stationary robot without mission blocks route",
    "[traffic-live]") {

    auto g = graph();
    FixedRouteGate gate;

    auto a = route("A", 0);
    auto wanted = a;
    wanted.nodes = {0, 2, 3};
    wanted.edges = {0, 1};

    std::vector<ProtectedRoute> held = {a};
    auto robots = occupants();

    robots[1] = {"B", "test", "2", true, false};
    CHECK_FALSE(gate.check(g, robots, held, wanted).granted);

    robots[1].node = "4";
    CHECK(gate.check(g, robots, held, wanted).granted);
}

TEST_CASE(
    "fixed traffic: lost connection retains issued base",
    "[traffic-live]") {

    auto g = graph();
    FixedRouteGate gate;

    auto a = route("A", 0);
    auto b = route("B", 1);

    a.nodes = {0, 2, 3};
    a.edges = {0, 1};

    auto wanted = b;
    wanted.nodes = {1, 2, 4};
    wanted.edges = {2, 3};

    std::vector<ProtectedRoute> held = {a, b};
    auto robots = occupants();

    robots[0].stationary = false;
    robots[0].node.clear();

    CHECK_FALSE(gate.check(g, robots, held, wanted).granted);
}

TEST_CASE(
    "fixed traffic: unknown position and external mission block grants",
    "[traffic-live]") {

    auto g = graph();
    FixedRouteGate gate;

    auto a = route("A", 0);
    auto wanted = a;
    wanted.nodes = {0, 2, 3};
    wanted.edges = {0, 1};

    std::vector<ProtectedRoute> held = {a};
    auto robots = occupants();

    SECTION("unknown map") {
        robots[1].map.clear();
    }

    SECTION("unknown node") {
        robots[1].node.clear();
        robots[1].has_mission = false;
    }

    SECTION("unknown active base") {
    }

    CHECK_FALSE(gate.check(g, robots, held, wanted).granted);
}

TEST_CASE(
    "fixed traffic: protected prefix and version cannot change",
    "[traffic-live]") {

    auto g = graph();
    FixedRouteGate gate;

    auto a = route("A", 0);
    auto wanted = a;
    wanted.nodes = {0, 2, 3};
    wanted.edges = {0, 1};

    std::vector<ProtectedRoute> held = {a};
    auto robots = occupants();
    robots.pop_back();

    SECTION("version") {
        wanted.version = 2;
    }

    SECTION("key") {
        wanted.key = "other/s0";
    }

    SECTION("node") {
        wanted.nodes = {1, 2, 4};
        wanted.edges = {2, 3};
    }

    CHECK_THROWS_AS(
        gate.check(g, robots, held, wanted),
        std::invalid_argument);
}

TEST_CASE("A waiting robot can approach the reserved crossing", "[traffic-approach]") {
    auto g = graph();
    g.nodes.push_back({"5"});
    g.node_index.emplace("5", 5);
    g.edges.push_back({"14", 1, 4, 1});
    g.edges.push_back({"45", 4, 5, 1});
    g.edges.push_back({"52", 5, 2, 1});
    g.edges.push_back({"20", 2, 0, 1});

    auto a = route("A", 0);
    a.nodes = {0, 2, 3};
    a.edges = {0, 1};
    auto b = route("B", 1);
    auto wanted = b;
    wanted.nodes = {1, 4, 5, 2, 0};
    wanted.edges = {4, 5, 6, 7};

    auto robots = occupants();
    std::vector<ProtectedRoute> held{a, b};
    FixedRouteGate gate;
    const auto can_wait = [](std::uint32_t) { return true; };

    SECTION("advance to the last safe node and extend when the crossing clears") {
        const auto approach = gate.plan_extension(g, robots, held, wanted, can_wait);
        REQUIRE(approach.granted);
        CHECK(approach.released_nodes == 3);
        CHECK(approach.reason == "node 2 is reserved by robot A");
        CHECK_FALSE(gate.check(g, robots, held, wanted).granted);

        // B уже у границы 5. Пока A держит узел 2, новой выдачи нет.
        held[1].nodes = {1, 4, 5};
        held[1].edges = {4, 5};
        held[1].reached = wanted.reached = 2;
        CHECK_FALSE(gate.plan_extension(g, robots, held, wanted, can_wait).granted);

        held[0].reached = 2; // A подтвердил узел 3 за пересечением.
        const auto rest = gate.plan_extension(g, robots, held, wanted, can_wait);
        CHECK(rest.granted);
        CHECK(rest.released_nodes == 5);
        CHECK(rest.reason.empty());
    }
    SECTION("the closest stop would block another route") {
        const auto approach = gate.plan_extension(g, robots, held, wanted,
            [](std::uint32_t node) { return node == 4; });
        CHECK(approach.granted);
        CHECK(approach.released_nodes == 2);
    }
    SECTION("there is no safe stop") {
        const auto approach = gate.plan_extension(g, robots, held, wanted,
            [](std::uint32_t) { return false; });
        CHECK_FALSE(approach.granted);
        CHECK(approach.released_nodes == 1);
    }
    SECTION("the other robot's location is unknown") {
        robots[0].map.clear();
        const auto approach = gate.plan_extension(g, robots, held, wanted, can_wait);
        CHECK_FALSE(approach.granted);
        CHECK(approach.released_nodes == 0);
    }
}

TEST_CASE("Assignment routes avoid closing a cycle of waits", "[assignment-deadlock]") {
    auto g = graph();
    g.nodes.push_back({"5"});
    g.node_index.emplace("5", 5);
    g.edges = {{"01", 0, 1, 1}, {"13", 1, 3, 1}, {"02", 0, 2, 3}, {"23", 2, 3, 3},
               {"10", 1, 0, 1}, {"14", 1, 4, 1}, {"40", 4, 0, 1}, {"51", 5, 1, 1}};

    auto b = route("B", 5);
    b.nodes = {5, 1};
    b.edges = {7};

    // B ещё едет к 1, но дальше его блокирует A в узле 0.
    std::vector<TrafficOccupant> robots{{"A", "test", "0", true, false},
                                        {"B", "test", "5", false, true},
                                        {"C", "test", "4", true, false}};
    std::map<std::string, ProtectedRoute> held{{"B", b}};
    const std::vector<std::uint32_t> target{3};
    const std::vector<std::uint32_t> ordinary{0, 1, 3};
    const std::vector<std::uint32_t> detour{0, 2, 3};

    SECTION("ordinary waiting remains possible") {
        routing::Router router(g, 1);
        AssignmentTraffic traffic(g, robots, held);

        const auto chosen = traffic.route(router, "A", 0, target);
        REQUIRE(chosen);
        CHECK(chosen->nodes == ordinary);
    }

    SECTION("the next assignment sees the dependency recorded in this pass") {
        routing::Router router(g, 1);
        AssignmentTraffic traffic(g, robots, held);
        traffic.note_intent("B", {{5, 1, 0}, {7, 4}, 0}, 2);

        const auto chosen = traffic.route(router, "A", 0, target);
        REQUIRE(chosen);
        CHECK(chosen->nodes == detour);
        CHECK(chosen->seconds == 6);

        // Следующий поиск без фильтра снова может использовать исходный путь.
        const auto nominal = router.route(0, target);
        REQUIRE(nominal);
        CHECK(nominal->nodes == ordinary);
    }

    SECTION("an indirect dependency also closes a cycle") {
        routing::Router router(g, 1);
        AssignmentTraffic traffic(g, robots, held);
        traffic.note_intent("B", {{5, 1, 4}, {7, 5}, 0}, 2);
        traffic.note_intent("C", {{4, 0}, {6}, 0}, 1);

        const auto chosen = traffic.route(router, "A", 0, target);
        REQUIRE(chosen);
        CHECK(chosen->nodes == detour);
    }

    SECTION("without a detour there is no eligible initial route") {
        g.edges[2].max_speed = 0;
        routing::Router router(g, 1);
        AssignmentTraffic traffic(g, robots, held);
        traffic.note_intent("B", {{5, 1, 0}, {7, 4}, 0}, 2);

        CHECK_FALSE(traffic.route(router, "A", 0, target));
        const auto nominal = router.route(0, target);
        REQUIRE(nominal);
        CHECK(nominal->nodes == ordinary);
    }
}

TEST_CASE("Automatic assignment compares a free route with a short route and its wait",
          "[assignment-forecast]") {
    auto g = graph();
    g.nodes.resize(7);
    g.node_index.emplace("5", 5);
    g.node_index.emplace("6", 6);
    g.edges = {{"01", 0, 1, 1}, {"13", 1, 3, 1}, {"23", 2, 3, 5},
               {"41", 4, 1, 2}, {"15", 1, 5, 2}, {"06", 0, 6, 5}, {"63", 6, 3, 5}};
    auto peer = route("D", 4);
    peer.nodes = {4, 1, 5};
    peer.edges = {3, 4};
    std::optional<ForecastProgress> progress = ForecastProgress{DetourTiming::now, 0.5, 0, 2};
    const routing::Route direct{{0, 1, 3}, {0, 1}, 2};
    const routing::Route bypass{{0, 6, 3}, {5, 6}, 10};
    const routing::Route* expected = &direct;
    double expected_seconds = 6;
    bool near_wins = false;
    bool peer_waits_for_a = false;
    SECTION("six seconds with the queue is slower than five seconds free") {}
    SECTION("a longer free ride loses to the short route and its wait") {
        g.edges[2].length = 7;
        near_wins = true;
    }
    SECTION("a staged second edge alone supplies no ETA") {
        progress->confirmed_edges = 1;
        expected = &bypass;
        expected_seconds = 10;
    }
    SECTION("a stopped peer supplies no ETA") {
        progress.reset();
        expected = &bypass;
        expected_seconds = 10;
    }
    SECTION("a waiting dependency still excludes the direct route") {
        // D будет ждать выезда A из узла 0. A не должен выбрать путь через D.
        g.edges.push_back({"50", 5, 0, 1});
        peer_waits_for_a = true;
        expected = &bypass;
        expected_seconds = 10;
    }
    const std::array robots{TrafficOccupant{"A", "test", "0", true, false},
                            TrafficOccupant{"B", "test", "2", true, false},
                            TrafficOccupant{"D", "test", "4", false, true}};
    const TimedDetourPlanner planner(g, 1.0);
    const DetourTiming timing{planner, [&](const ProtectedRoute&) {
        return DetourObservation{true, progress};
    }, {}};
    AssignmentTraffic snapshot(g, robots, {{"D", peer}}, &timing);
    if (peer_waits_for_a) snapshot.note_intent("D", {{5, 0}, {7}, 1}, 1);
    routing::Router router(g, 1);
    constexpr std::array target{3U};
    const auto near = snapshot.assess(router, "A", 0, target);
    const auto far = snapshot.assess(router, "B", 2, target);
    REQUIRE(near);
    REQUIRE(far);
    REQUIRE(near->seconds);
    REQUIRE(far->seconds);
    CHECK(near->route.nodes == expected->nodes);
    CHECK(*near->seconds == expected_seconds);
    CHECK((*near->seconds < *far->seconds) == near_wins);
    CHECK(near->clear == (expected == &bypass));
    CHECK(far->clear);

    const auto immediately = snapshot.assess(router, "A", 0, target, true);
    REQUIRE(immediately);
    CHECK(immediately->clear);
    CHECK(immediately->route.nodes == bypass.nodes);
    CHECK(immediately->seconds == 10.0);
}

TEST_CASE("A stopped robot can bypass a blocked continuation", "[solo-detour]") {
    auto g = graph();
    g.nodes.push_back({"5"});
    g.node_index.emplace("5", 5);
    // Уже выдано 4→0. Номинально дальше через 1, объезд проходит через 2.
    g.edges = {{"40", 4, 0, 1}, {"01", 0, 1, 1}, {"13", 1, 3, 1},
               {"02", 0, 2, 3}, {"23", 2, 3, 3}, {"05", 0, 5, 1}, {"51", 5, 1, 1}};
    routing::Router router(g, 1);
    FixedRouteGate gate;
    auto base = route("A", 4);
    base.nodes.push_back(0);
    base.edges.push_back(0);
    base.reached = 1;
    auto wanted = base;
    wanted.nodes = {4, 0, 1, 3};
    wanted.edges = {0, 1, 2};
    std::vector<TrafficOccupant> robots{{"A", "test", "0", false, true},
                                        {"B", "test", "1", true, false}};
    const auto plan = [&] {
        return gate.plan_extension(g, robots, std::span(&base, 1), wanted,
                                   [](std::uint32_t) { return true; }, &router);
    };

    SECTION("both continuations are occupied") {
        robots.push_back({"C", "test", "2", true, false});
        const auto result = plan();
        CHECK_FALSE(result.granted);
        CHECK_FALSE(result.detour);
        CHECK(result.reason == "node 1 is reserved by robot B");
        return;
    }
    SECTION("the robot is still approaching its released boundary") {
        base.reached = wanted.reached = 0;
        robots[0].node = "4";
        const auto result = plan();
        CHECK_FALSE(result.granted);
        CHECK_FALSE(result.detour);
        return;
    }
    SECTION("there is a safe ordinary approach") {
        wanted.nodes = {4, 0, 5, 1, 3};
        wanted.edges = {0, 5, 6, 2};
        // Объезд через 2 закрыт. Можно лишь подъехать к безопасному узлу 5.
        robots.push_back({"C", "test", "2", true, false});
        const auto result = plan();
        REQUIRE(result.granted);
        CHECK(result.released_nodes == 3);
        CHECK_FALSE(result.detour);
        return;
    }
    SECTION("the original path can be released") {
        robots[1].node = "5";
        const auto result = plan();
        REQUIRE(result.granted);
        CHECK(result.released_nodes == 4);
        CHECK_FALSE(result.detour);
        return;
    }

    const auto result = plan();
    REQUIRE(result.granted);
    REQUIRE(result.detour);
    CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 2, 3});
    CHECK(result.detour->edges == std::vector<std::uint32_t>{3, 4});
    CHECK(result.released_nodes == 4);
    CHECK(base.nodes == std::vector<std::uint32_t>{4, 0});

    // После записи проверяем именно выделенный путь на обновившемся снимке.
    auto reserved = base;
    reserved.nodes = {4, 0, 2, 3};
    reserved.edges = {0, 3, 4};
    robots.push_back({"C", "test", "2", true, false});
    CHECK_FALSE(gate.check(g, robots, std::span(&reserved, 1), reserved).granted);
    robots.back().node = "5";
    CHECK(gate.check(g, robots, std::span(&reserved, 1), reserved).granted);
}

TEST_CASE("First release on a new step can wait for route comparison", "[traffic-step-start]") {
    auto g = graph();
    // Короткий путь 0–1–2–3. Из 0 можно объехать через 4, прежде чем проехать узел 1.
    g.edges = {{"01", 0, 1, 1}, {"12", 1, 2, 1}, {"23", 2, 3, 1},
               {"04", 0, 4, 4}, {"43", 4, 3, 4}};
    auto base = route("A", 0);
    base.key = "trip/0/s1";
    auto wanted = base;
    wanted.nodes = {0, 1, 2, 3};
    wanted.edges = {0, 1, 2};
    std::vector<TrafficOccupant> robots{{"A", "test", "0", true, true},
                                        {"B", "test", "2", true, false}};
    routing::Router router(g, 1);
    FixedRouteGate gate;
    const auto plan = [&](bool confirmed) {
        return gate.plan_extension(g, robots, std::span(&base, 1), wanted,
                                   [](std::uint32_t) { return true; },
                                   confirmed ? &router : nullptr, nullptr, !confirmed);
    };

    SECTION("a free route can be released while the step is being confirmed") {
        robots.pop_back();
        const auto result = plan(false);
        REQUIRE(result.granted);
        CHECK(result.released_nodes == 4);
        CHECK_FALSE(result.detour);

        // Пока ждали запись команды, другой робот занял один из выбранных узлов.
        robots.push_back({"B", "test", "2", true, false});
        CHECK_FALSE(gate.check(g, robots, std::span(&wanted, 1), wanted).granted);
    }
    SECTION("the first moving update takes the available detour") {
        const auto pending = plan(false);
        CHECK_FALSE(pending.granted);
        CHECK(pending.released_nodes == 1);
        CHECK_FALSE(pending.detour);

        const auto result = plan(true);
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 4, 3});
        CHECK(result.released_nodes == 3);
    }
    SECTION("a blocked detour leaves a safe approach after confirmation") {
        robots.push_back({"C", "test", "4", true, false});
        CHECK_FALSE(plan(false).granted);
        const auto result = plan(true);
        REQUIRE(result.granted);
        CHECK_FALSE(result.detour);
        CHECK(result.released_nodes == 2);
    }
}

TEST_CASE("live traffic: SIPP compares waiting with an open detour", "[sipp-live-detour][detour-state-wait]") {
    auto g = graph();
    // Короткий путь 0→1→3 за 2 с, объезд 0→2→3 за 10 с.
    // B занимает 1 и едет в 4. Ресурс 1 освободится после подтверждения 4.
    g.edges = {{"01", 0, 1, 1}, {"13", 1, 3, 1}, {"02", 0, 2, 5},
               {"23", 2, 3, 5}, {"14", 1, 4, 16}};
    const auto a = route("A", 0);
    auto b = route("B", 1);
    b.nodes = {1, 4};
    b.edges = {4};
    auto wanted = a;
    wanted.nodes = {0, 1, 3};
    wanted.edges = {0, 1};
    auto robots = occupants();
    robots[1].stationary = false;

    routing::Router router(g, 1.0);
    const TimedDetourPlanner planner(g, 1.0);
    std::optional<ForecastProgress> progress = ForecastProgress{DetourTiming::now, 0.125};
    std::optional<DetourOrder> moving_order = DetourOrder{g.version, 4};
    bool fresh = true;
    DetourTiming timing{planner, [&](const ProtectedRoute&) {
        return DetourObservation{fresh, progress, moving_order};
    }, {}};
    const auto plan = [&] {
        const std::vector held{a, b};
        return FixedRouteGate{}.plan_extension(g, robots, held, wanted,
            [](std::uint32_t) { return true; }, &router, &timing);
    };

    const auto check_detour = [](const GateResult& result) {
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 2, 3});
        CHECK(result.released_nodes == 3);
    };

    SECTION("a gap between states keeps the original deadline and protects the busy node") {
        const auto waiting = plan();
        REQUIRE_FALSE(waiting.granted);
        REQUIRE(waiting.wait);
        CHECK(waiting.released_nodes == 1);
        CHECK(waiting.reason.ends_with("(SIPP waits for confirmed release)"));
        CHECK(waiting.wait->blocker_order == moving_order);
        timing.waiting = &*waiting.wait;
        // Координаты уже стары для SIPP. Последний state подтверждал движение B
        // по тому же заказу, а срок, выбранный при сравнении, ещё действует.
        fresh = false;
        progress.reset();
        timing.tick += std::chrono::seconds(3);
        const auto held = plan();
        REQUIRE_FALSE(held.granted);
        REQUIRE(held.wait);
        CHECK_FALSE(held.detour);
        CHECK(held.wait->until == waiting.wait->until);
        CHECK(held.released_nodes == 1);
        const std::array reserved{a, b};
        CHECK_FALSE(FixedRouteGate{}.check(g, robots, reserved, wanted).granted);

        // Только следующее подтверждение 4 освобождает узел 1.
        b.reached = 1;
        robots[1].node = "4";
        moving_order.reset();
        const auto released = plan();
        REQUIRE(released.granted);
        CHECK_FALSE(released.detour);
        CHECK_FALSE(released.wait);
        CHECK(released.released_nodes == 3);
    }

    SECTION("a changed order is compared again within the original time limit") {
        const auto waiting = plan();
        REQUIRE(waiting.wait);
        timing.waiting = &*waiting.wait;
        timing.tick += std::chrono::seconds(3);
        moving_order = DetourOrder{g.version, 5};
        // В новом state движение снова подтверждено. Короткий путь ещё выгоден,
        // а у робота A остаётся прежний бюджет ожидания.
        const auto recalculated = plan();
        REQUIRE_FALSE(recalculated.granted);
        REQUIRE(recalculated.wait);
        CHECK(recalculated.wait->blocker_order == moving_order);
        CHECK(recalculated.wait->until == waiting.wait->until);
    }

    SECTION("an exhausted deadline or unconfirmed motion ends the wait") {
        const auto waiting = plan();
        REQUIRE(waiting.wait);
        timing.waiting = &*waiting.wait;
        SECTION("maximum useful wait exhausted, even after an order change") {
            moving_order = DetourOrder{g.version, 5};
            timing.tick = waiting.wait->until;
        }
        SECTION("fresh state reports a stop") {
            progress.reset();
            moving_order.reset();
        }
        SECTION("the old order no longer matches the reserved route") {
            b.key = "B/1/s0";
            progress.reset();
            moving_order.reset();
        }
        SECTION("no matching state within the allowed interval") {
            fresh = false;
            progress.reset();
            moving_order.reset();
        }
        const auto result = plan();
        CHECK_FALSE(result.wait);
        check_detour(result);
    }

    SECTION("long or unknown wait: the free detour is issued") {
        SECTION("long") { progress->remaining_fraction = 1.0; }
        SECTION("unknown") { progress.reset(); }
        check_detour(plan());
    }
}

TEST_CASE("An accepted exit permits a bounded wait before a long detour", "[short-detour-wait]") {
    auto g = graph();
    g.node_index.emplace("5", g.nodes.size());
    g.nodes.push_back({.id = "5"});
    // A только что проехал 2→0. Короткий путь 0→1→3, объезд возвращает в 2.
    // B держит 1, пока едет 4→1→5. Свежих координат для SIPP нет.
    g.edges = {{"20", 2, 0, 5}, {"01", 0, 1, 1}, {"13", 1, 3, 1},
               {"02", 0, 2, 5}, {"23", 2, 3, 7}, {"41", 4, 1, 1}, {"15", 1, 5, 1}};
    std::array held{route("A", 2), route("B", 4)};
    held[0].nodes.push_back(0);
    held[0].edges = {0};
    held[0].reached = 1;
    auto& owner = held[1];
    owner.nodes = {4, 1, 5};
    owner.edges = {5, 6};
    auto wanted = held[0];
    wanted.nodes = {2, 0, 1, 3};
    wanted.edges = {0, 1, 2};
    auto robots = occupants();
    robots[1].node = "4";

    std::size_t confirmed_edges = 2;
    auto tick = std::chrono::steady_clock::time_point{};
    const DetourWait* previous = nullptr;
    bool opposing_ready = false;
    const auto plan = [&] {
        routing::Router router(g, 1.0);
        const TimedDetourPlanner planner(g, 1.0);
        const DetourTiming timing{planner, [&](const ProtectedRoute&) {
            return DetourObservation{.confirmed_exit_edges = confirmed_edges};
        }, tick, previous, [&](std::span<const std::uint32_t> path) {
            return opposing_ready && path[1] == 1;
        }};
        return FixedRouteGate{}.plan_extension(g, robots, held, wanted,
            [](std::uint32_t) { return true; }, &router, &timing);
    };

    SECTION("waiting protects the route and expires even after peer progress") {
        const auto initial = plan();
        REQUIRE(initial.wait);
        CHECK(initial.wait->confirmed_exit);
        CHECK_FALSE(initial.granted);
        CHECK(initial.released_nodes == 2);
        CHECK(initial.wait->until - tick == std::chrono::seconds(10));
        CHECK_FALSE(FixedRouteGate{}.check(g, robots, held, wanted).granted);
        previous = &*initial.wait;
        tick += std::chrono::seconds(1);
        owner.reached = 1;
        robots[1].node = "1";
        confirmed_edges = 1;
        const auto updated = plan();
        REQUIRE(updated.wait);
        CHECK(updated.wait->until == initial.wait->until);

        SECTION("confirmed arrival past the block opens the direct route") {
            owner.reached = 2;
            robots[1].node = "5";
            const auto open = plan();
            REQUIRE(open.granted);
            CHECK_FALSE(open.detour);
            CHECK_FALSE(open.wait);
            CHECK(open.released_nodes == wanted.nodes.size());
        }
        SECTION("an occupied route after the deadline leads to a detour") {
            tick = initial.wait->until;
            const auto detour = plan();
            REQUIRE(detour.granted);
            REQUIRE(detour.detour);
            CHECK(detour.detour->nodes == std::vector<std::uint32_t>{0, 2, 3});
        }
    }

    SECTION("take an available detour when waiting lacks an advantage") {
        SECTION("the accepted base stops on the busy node") { confirmed_edges = 1; }
        SECTION("the detour takes less time than waiting and driving directly") {
            g.edges[3].length = g.edges[4].length = 2;
        }
        SECTION("a ready opposing robot would take the short route") { opposing_ready = true; }
        const auto result = plan();
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        CHECK_FALSE(result.wait);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 2, 3});
    }
}

TEST_CASE("A return to the last node waits once for an accepted departure State", "[detour-state-review]") {
    auto g = graph();
    g.node_index.emplace("5", g.nodes.size());
    g.nodes.push_back({.id = "5"});
    // У A уже выдано 2→0. По короткому пути 0→1→3 мешает B, объезд возвращает в 2.
    g.edges = {{"20", 2, 0, 5}, {"01", 0, 1, 1}, {"13", 1, 3, 1},
               {"02", 0, 2, 5}, {"23", 2, 3, 7}, {"41", 4, 1, 1}, {"15", 1, 5, 5}};
    std::array held{route("A", 2), route("B", 4)};
    held[0].nodes = {2, 0};
    held[0].edges = {0};
    held[0].reached = 1;
    auto& owner = held[1];
    owner.nodes = {4, 1, 5};
    owner.edges = {5, 6};
    auto wanted = held[0];
    wanted.nodes = {2, 0, 1, 3};
    wanted.edges = {0, 1, 2};
    auto robots = occupants();
    robots[1].node = "4";

    routing::Router router(g, 1.0);
    const TimedDetourPlanner planner(g, 1.0);
    DetourObservation state{.confirmed_exit_edges = 2, .departure_state_ms = 42};
    DetourTiming timing{planner, [&](const ProtectedRoute&) { return state; }, {}};
    const auto plan = [&] {
        return FixedRouteGate{}.plan_extension(g, robots, held, wanted,
            [](std::uint32_t) { return true; }, &router, &timing);
    };
    const auto expect_detour = [&] {
        const auto result = plan();
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        CHECK_FALSE(result.wait);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 2, 3});
    };

    SECTION("the accepted base must actually clear the busy node") {
        state.confirmed_exit_edges = 1;
        expect_detour();
    }
    SECTION("a ready opposing robot on the short path makes the detour preferable") {
        timing.ready_opposing = [](std::span<const std::uint32_t> path) { return path[1] == 1; };
        expect_detour();
    }
    SECTION("the window uses the remaining budget of a previous wait") {
        const DetourWait previous{held[0].key, "previous owner", "previous base", 0,
            timing.tick + std::chrono::milliseconds(250), "confirmed exit", {}, {}, true};
        timing.waiting = &previous;
        const auto result = plan();
        REQUIRE(result.wait);
        REQUIRE(result.wait->review);
        CHECK(result.wait->review->until == previous.until);
        timing.waiting = &*result.wait;
        timing.tick = previous.until;
        expect_detour();
    }
    SECTION("the next State can change the choice without moving the deadline") {
        const auto first = plan();
        REQUIRE(first.wait);
        REQUIRE(first.wait->review);
        CHECK_FALSE(first.granted);
        CHECK_FALSE(first.detour);
        CHECK(first.wait->review->until - timing.tick == std::chrono::seconds(1));
        CHECK_FALSE(FixedRouteGate{}.check(g, robots, held, wanted).granted);
        timing.waiting = &*first.wait;
        timing.tick += std::chrono::milliseconds(200);
        SECTION("a duplicate State keeps the same deadline") {
            const auto still = plan();
            REQUIRE(still.wait);
            REQUIRE(still.wait->review);
            CHECK(still.wait->review->until == first.wait->review->until);
        }
        SECTION("confirmed motion permits an updated wait, actual clearance permits movement") {
            state = {.fresh = true, .progress = ForecastProgress{DetourTiming::now, 0.9},
                .moving_order = DetourOrder{1, 1}, .confirmed_exit_edges = 2};
            const auto moving = plan();
            REQUIRE(moving.wait);
            CHECK(moving.wait->until == first.wait->until);
            CHECK_FALSE(moving.granted);
            timing.waiting = &*moving.wait;
            timing.tick += std::chrono::seconds(6);
            owner.reached = 2;
            robots[1].node = "5";
            const auto cleared = plan();
            REQUIRE(cleared.granted);
            CHECK_FALSE(cleared.detour);
            CHECK(cleared.released_nodes == wanted.nodes.size());
        }
        SECTION("absence of the next State sends the detour at the review deadline") {
            timing.tick = first.wait->review->until;
            expect_detour();
        }
        SECTION("a paused blocker has no accepted departure evidence") {
            state = {};
            expect_detour();
        }
        SECTION("a new stopped State does not restart the review") {
            state.departure_state_ms = 242;
            expect_detour();
        }
        SECTION("a new blocker does not restart the review") {
            owner.robot = robots[1].robot = "C";
            owner.key = "C/s0";
            state.departure_state_ms = 242;
            expect_detour();
        }
    }
}

TEST_CASE("SIPP checks the ready opposing queue before committing to a wait", "[ready-opposing-detour]") {
    auto g = graph();
    for (const auto id : {"5", "6", "7"}) {
        g.node_index.emplace(id, g.nodes.size());
        g.nodes.push_back({id});
    }
    // A: 0→1→3 за 2 с или 0→2→3 за 10 с. B скоро освободит 1.
    // C стоит перед 5→3→1→6, где 3→1 идёт навстречу короткому пути.
    g.edges = {{"01", 0, 1, 1}, {"13", 1, 3, 1}, {"02", 0, 2, 5}, {"23", 2, 3, 5},
               {"14", 1, 4, 2}, {"53", 5, 3, 3}, {"31", 3, 1, 8}, {"16", 1, 6, 4},
               {"75", 7, 5, 1}, {"72", 7, 2, 1}, {"20", 2, 0, 5}};
    const auto a = route("A", 0);
    auto b = route("B", 1);
    b.nodes = {1, 4};
    b.edges = {4};
    auto c = route("C", 5);
    auto wanted = a;
    wanted.nodes = {0, 1, 3};
    wanted.edges = {0, 1};
    auto robots = occupants();
    robots[1].stationary = false;
    robots.push_back({"C", "test", "5", true, true});
    std::vector<std::string> opposing{"5", "3", "1", "6"};
    const std::vector<std::string> second_opposing{"7", "2", "0"};
    bool ready = true;
    bool second_ready = false;
    bool fresh = true;

    routing::Router router(g, 1.0);
    const TimedDetourPlanner planner(g, 1.0);
    DetourTiming timing{planner, [&](const ProtectedRoute& held) -> DetourObservation {
        if (held.robot != "B") return {};
        std::optional<ForecastProgress> motion;
        if (fresh) motion = ForecastProgress{DetourTiming::now, 1.0};
        return {fresh, motion, DetourOrder{g.version, 1}};
    }, {}, nullptr, [&](std::span<const std::uint32_t> path) {
        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            const auto& from = g.nodes[path[i]].id;
            const auto& to = g.nodes[path[i + 1]].id;
            if ((ready && reverse_at_entry(opposing, from, to)) ||
                (second_ready && reverse_at_entry(second_opposing, from, to))) return true;
        }
        return false;
    }};

    const auto plan = [&] {
        std::vector held{a, b, c};
        if (second_ready) held.push_back(route("D", 7));
        return FixedRouteGate{}.plan_extension(g, robots, held, wanted,
            [](std::uint32_t) { return true; }, &router, &timing);
    };
    const auto check_detour = [](const GateResult& chosen) {
        REQUIRE(chosen.granted);
        REQUIRE(chosen.detour);
        CHECK_FALSE(chosen.wait);
        CHECK(chosen.detour->nodes == std::vector<std::uint32_t>{0, 2, 3});
        CHECK(chosen.reason.find("ready opposing request") != std::string::npos);
    };

    SECTION("a ready opposing request makes the open detour preferable") {
        check_detour(plan());
    }
    SECTION("a ready request also invalidates a saved wait without new motion telemetry") {
        ready = false;
        const auto first = plan();
        REQUIRE(first.wait);
        CHECK(first.wait->timed_path == wanted.nodes);
        timing.waiting = &*first.wait;
        timing.tick += std::chrono::seconds(1);
        fresh = false;
        ready = true;
        check_detour(plan());
    }
    SECTION("a claim farther from its entry preserves the wait") {
        c.nodes = {7};
        robots.back().node = "7";
        opposing.insert(opposing.begin(), "7");
        CHECK(plan().wait);
    }
    SECTION("an unconfirmed claim preserves the wait") {
        ready = false;
        CHECK(plan().wait);
    }
    SECTION("a ready claim on both paths preserves the wait") {
        second_ready = true;
        robots.push_back({"D", "test", "7", true, true});
        CHECK(plan().wait);
    }
    SECTION("a physically blocked detour gives no permission to move") {
        robots.push_back({"parked", "test", "2", true, false});
        const auto blocked = plan();
        CHECK_FALSE(blocked.granted);
        CHECK_FALSE(blocked.detour);
        CHECK(blocked.released_nodes == 1);
    }
}

TEST_CASE("An approach to a detour uses reservations installed for the winner", "[group-detour-approach]") {
    auto g = graph();
    for (const auto id : {"5", "6", "7"}) {
        g.node_index.emplace(id, g.nodes.size());
        g.nodes.push_back({id});
    }
    // A дошёл по своей base до 0. Новый путь идёт через 1 и 2 к общей точке 3.
    // B получает проезд с 5 и может занять либо 3, либо сам подъезд через 1.
    g.edges = {{"70", 7, 0, 1}, {"01", 0, 1, 1}, {"12", 1, 2, 1}, {"23", 2, 3, 1},
               {"34", 3, 4, 1}, {"53", 5, 3, 1}, {"36", 3, 6, 1}, {"51", 5, 1, 1}, {"16", 1, 6, 1}};
    auto approach = route("A", 7);
    approach.nodes.push_back(0);
    approach.edges.push_back(0);
    approach.reached = 1;
    auto winner = route("B", 5);
    std::array held{approach, winner};
    const std::array robots{TrafficOccupant{"A", "test", "0", true, true},
                            TrafficOccupant{"B", "test", "5", true, true}};
    const routing::Route detour{{0, 1, 2, 3, 4}, {1, 2, 3, 4}, 4.0};
    const FixedRouteGate gate;
    bool usable_stop = true;
    bool expect_approach = true;
    const auto can_wait = [&](auto node) { return usable_stop && node == 2; };

    REQUIRE(gate.detour_approach_clear(g, robots, held, approach, detour, 2, can_wait));

    winner.nodes = {5, 3, 6};
    winner.edges = {5, 6};
    SECTION("the winner takes the shared section and leaves the approach open") {}
    SECTION("the winner also reserves a node on the approach") {
        winner.nodes = {5, 1, 6};
        winner.edges = {7, 8};
        expect_approach = false;
    }
    SECTION("the final node is free but waiting there is inadmissible") {
        usable_stop = false;
        expect_approach = false;
    }

    REQUIRE(gate.check(g, robots, held, winner).granted);
    held[1] = winner;
    CHECK(gate.detour_approach_clear(g, robots, held, approach, detour, 2, can_wait) == expect_approach);

    // Даже при доступном подъезде объезд целиком ещё нельзя выдать.
    auto full = approach;
    full.nodes = {7, 0, 1, 2, 3, 4};
    full.edges = {0, 1, 2, 3, 4};
    CHECK_FALSE(gate.check(g, robots, held, full).granted);
}

TEST_CASE("A stopped robot can take a detour before the ordinary approach", "[preemptive-detour]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"start"}, {"n008"}, {"n006"}, {"n005"}, {"n004"}, {"n001"}, {"n019"}, {"exit"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i)
        g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"start-n008", 0, 1, 1}, {"n008-n006", 1, 2, 1}, {"n006-n005", 2, 3, 1},
               {"n005-n004", 3, 4, 1}, {"n004-n001", 4, 5, 1}, {"n006-n019", 2, 6, 5},
               {"n019-n001", 6, 5, 5}, {"n004-exit", 4, 7, 16}};

    const ProtectedRoute base{"A", "A/s1", "test", 1, {0, 1}, {0}, 1};
    const ProtectedRoute wanted{"A", "A/s1", "test", 1, {0, 1, 2, 3, 4, 5}, {0, 1, 2, 3, 4}, 1};
    const ProtectedRoute blocker{"B", "B/s0", "test", 1, {4, 7}, {7}, 0};
    std::vector held{base, blocker};
    std::vector<TrafficOccupant> robots{{"A", "test", "n008", true, true},
                                        {"B", "test", "n004", false, true}};
    routing::Router router(g, 1.0);
    const TimedDetourPlanner planner(g, 1.0);
    std::optional<ForecastProgress> progress = ForecastProgress{DetourTiming::now, 0.25};
    const DetourTiming timing{planner, [&](const ProtectedRoute&) {
        return DetourObservation{true, progress};
    }, {}};
    const auto plan = [&] {
        return FixedRouteGate{}.plan_extension(g, robots, held, wanted,
            [](std::uint32_t) { return true; }, &router, &timing);
    };

    SECTION("waiting is slow or its duration is unknown") {
        SECTION("known slow release") { progress = ForecastProgress{DetourTiming::now, 1.0}; }
        SECTION("no release forecast") { progress.reset(); }

        // n005 безопасен для остановки, но заезд туда оставит ответвление позади.
        const auto result = plan();
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{1, 2, 6, 5});
        CHECK(result.detour->edges == std::vector<std::uint32_t>{1, 5, 6});
        CHECK(result.released_nodes == 5);
    }

    SECTION("a short forecast wait favors the safe approach") {
        // B освободит n004 примерно за 4,5 с. Исходный ход до цели
        // с небольшой паузой быстрее объезда за 11 с.
        const auto result = plan();
        REQUIRE(result.granted);
        CHECK_FALSE(result.detour);
        CHECK_FALSE(result.wait);
        CHECK(result.released_nodes == 4); // Резерв заканчивается перед занятым n004.
    }

    SECTION("the detour is also blocked") {
        robots.push_back({"C", "test", "n019", true, false});
        const auto result = plan();
        REQUIRE(result.granted);
        CHECK_FALSE(result.detour);
        CHECK(result.released_nodes == 4); // До n005 включительно. n004 остаётся занятым.
        CHECK(result.reason == "node n004 is reserved by robot B");
    }

    SECTION("the original route is open") {
        held[1].reached = 1;
        robots[1].node = "exit";
        const auto result = plan();
        REQUIRE(result.granted);
        CHECK_FALSE(result.detour);
        CHECK(result.released_nodes == wanted.nodes.size());
        CHECK(result.reason.empty());
    }
}

TEST_CASE("traffic: a near transit sample keeps the faster short route", "[traffic-transit]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"B", 0, 0}, {"X", 2, 0}, {"C", 6, 0},
               {"W", 6, -8}, {"P", 2, -3}, {"Y", 2, 4}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i)
        g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"BX", 0, 1, 2}, {"XC", 1, 2, 4}, {"BW", 0, 3, 10}, {"WC", 3, 2, 8},
               {"PX", 4, 1, 3, 0.5}, {"XY", 1, 5, 4}};

    const ProtectedRoute base{"A", "A/s0", "test", 1, {0}, {}, 0};
    const ProtectedRoute wanted{"A", "A/s0", "test", 1, {0, 1, 2}, {0, 1}, 0};
    const ProtectedRoute peer{"D", "D/s0", "test", 1, {4, 1, 5}, {4, 5}, 1};
    std::vector held{base, peer};
    std::vector<TrafficOccupant> robots{{"A", "test", "B", true, true},
                                       {"D", "test", "X", false, true}};
    routing::Router router(g, 1.0);
    const TimedDetourPlanner planner(g, 1.0);
    const FixedRouteGate gate;
    // D подтвердил X, но до центра осталось 0,375 м на ребре со скоростью 0,5 м/с.
    ForecastPose pose{DetourTiming::now, 2, -0.375, std::numbers::pi_v<double> / 2};
    const auto observe = [&](const ProtectedRoute& route) {
        return DetourObservation{true, planner.forecast.progress_at(
            g, route.edges, route.reached, pose, 0.5)};
    };
    const DetourTiming timing{planner, observe, {}};
    const auto plan = [&] {
        return gate.plan_extension(g, robots, held, wanted,
            [](std::uint32_t) { return true; }, &router, &timing);
    };

    SECTION("arrival forecast includes the remainder before X") {
        const auto observation = observe(peer);
        REQUIRE(observation.progress);
        const ForecastBase view{1, std::span(peer.nodes).subspan(1),
                                std::span(peer.edges).subspan(1), observation.progress};
        const auto table = planner.forecast.build(DetourTiming::now, std::span(&view, 1),
                                                  DetourTiming::limits);
        REQUIRE(table);
        // 2,0 с на шкале SIPP + 0,75 с до X + 4,0 с до Y + 0,5 с запаса.
        CHECK(table->safe_intervals(table->resources().node_resource(1), {2'000, 10'000}) ==
              std::vector<Interval>{{7'250, 10'000}});

        const auto waiting = plan();
        REQUIRE(waiting.wait);
        CHECK_FALSE(waiting.granted);
        CHECK(waiting.released_nodes == 1);
        CHECK_FALSE(gate.check(g, robots, held, wanted).granted);

        // Только подтверждение Y позволяет выдать X по тому же маршруту.
        held[1].reached = 2;
        robots[1].node = "Y";
        const auto direct = plan();
        CHECK(direct.granted);
        CHECK_FALSE(direct.detour);
        CHECK(direct.released_nodes == 3);
    }

    SECTION("a pose without a matching transit observation leaves the detour available") {
        SECTION("too far from X") { pose.y = -0.625; }
        SECTION("heading back toward P") { pose.theta = -pose.theta; }
        const auto detour = plan();
        REQUIRE(detour.granted);
        REQUIRE(detour.detour);
        CHECK(detour.detour->nodes == std::vector<std::uint32_t>{0, 3, 2});
    }
}

TEST_CASE("traffic: release a safe prefix of a blocked alternative", "[alternative-approach]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"X"}, {"C"}, {"P"}, {"Q"}, {"Y"}, {"U"}, {"Z"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i)
        g.node_index.emplace(g.nodes[i].id, i);

    // Исходный ход A-X-C закрыт в X. На A-P-Q-Y-C проехать можно до Q.
    // Z — тупиковая ветка. Выход из неё проходит через исходную точку A.
    g.edges = {{"UA", 6, 0, 1}, {"AX", 0, 1, 1}, {"XC", 1, 2, 5},
               {"AP", 0, 3, 2}, {"PQ", 3, 4, 1}, {"QY", 4, 5, 2}, {"YC", 5, 2, 2},
               {"AZ", 0, 7, .5}, {"ZA", 7, 0, .5}};
    const ProtectedRoute base{"lead", "lead/s0", "test", 1, {6, 0}, {0}, 1};
    const ProtectedRoute wanted{"lead", "lead/s0", "test", 1, {6, 0, 1, 2}, {0, 1, 2}, 1};
    const std::vector<TrafficOccupant> robots{{"lead", "test", "A", true, true},
                                             {"peer-x", "test", "X", true, false},
                                             {"peer-y", "test", "Y", true, false}};
    routing::Router router(g, 1.0);
    const FixedRouteGate gate;
    const auto plan = [&](const FixedRouteGate::CanWait& can_wait) {
        return gate.plan_extension(g, robots, std::span(&base, 1), wanted, can_wait, &router);
    };

    SECTION("the command contains the complete path and releases it only through Q") {
        const auto result = plan([](std::uint32_t) { return true; });
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 3, 4, 5, 2});
        CHECK(result.detour->edges == std::vector<std::uint32_t>{3, 4, 5, 6});
        CHECK(result.released_nodes == 4); // Выдано U-A-P-Q. Узлы Y и C остаются в плане.
    }
    SECTION("a free node needed by a neighbor is skipped") {
        const auto result = plan([](std::uint32_t node) { return node != 4; });
        REQUIRE(result.granted);
        REQUIRE(result.detour);
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{0, 3, 4, 5, 2});
        CHECK(result.released_nodes == 3); // Остановка в P, проезд через Q остаётся доступен соседу.
    }
    SECTION("if both stops are needed, stay at A instead of driving into the spur") {
        const auto result = plan([](std::uint32_t node) { return node != 3 && node != 4; });
        CHECK_FALSE(result.granted);
        CHECK_FALSE(result.detour);
        CHECK(result.released_nodes == 2);
    }
}

TEST_CASE("Opposing horizons have one clear exit across linked junctions", "[junction-stall]") {
    // Геометрия маршрута №3 на v10. На n018 и n050 нельзя ждать встречного.
    Graph g;
    g.nodes.resize(12);
    g.edges = {{"44-6",0,1,1}, {"6-18",1,2,1}, {"18-7",2,3,1}, {"7-50",3,4,1},
               {"50-8",4,5,1}, {"8-70",5,6,1}, {"70-58",6,7,1},
               {"55-6",8,1,1}, {"27-7",9,3,1}, {"40-8",10,5,1}, {"69-70",11,6,1}};
    const GrantWindow w(g, 1);
    constexpr std::array nodes{0U,1U,2U,3U,4U,5U,6U,7U};
    const auto path = std::span(nodes);
    const auto outside = [](std::size_t i) { return i == 7; };
    GrantWindow::PassageEdges oncoming;
    for (std::size_t i = 0; i < 6; ++i) oncoming.set(i);

    CHECK(w.junction_end(path.first(1), path, 7, true, outside) == 0); // Уступающий.
    CHECK(w.junction_end(path.first(1), path, 7, true, outside, oncoming) == 7);
    CHECK(w.junction_end(path.first(1), path, 6, true, outside, oncoming) == 0); // Занят выход.
    CHECK(w.junction_end(path.first(1), path, 7, true, [](auto) { return false; }, oncoming) == 0);
    // Это два отдельных встречных участка. Одной выдачей связывать их нельзя.
    oncoming.reset(2);
    CHECK(w.junction_end(path.first(1), path, 7, true, outside, oncoming) == 0);
}

TEST_CASE("Two approaches share R-M-L and leave by separate exits", "[junction-stall][following-passage]") {
    // A и D стоят у R. В M оба ещё на общем пути, за L у каждого свой выезд.
    Graph g;
    g.nodes = {{"A"}, {"R"}, {"M"}, {"L"}, {"Y"}, {"D"}, {"W"}};
    g.edges = {{"AR",0,1,1}, {"DR",5,1,1}, {"RM",1,2,1}, {"ML",2,3,1},
               {"LY",3,4,1}, {"LW",3,6,1}};
    const GrantWindow window(g, 1);
    constexpr std::array nodes{0U,1U,2U,3U,4U};
    const auto path = std::span(nodes);
    const auto shared = [](auto i) { return i == 2; }; // Только R → M → L.
    const auto none = [](auto) { return false; };
    const auto exit = [](auto i) { return i == 4; };

    CHECK(window.junction_end(path.first(1), path, 4, true, exit) == 0);
    const auto pass = window.following_passage(path, 4, shared, none, exit);
    REQUIRE(pass.has_value());
    CHECK(pass->end == 4);
    CHECK(pass->edges.count() == 2);
    // До журнала проверяется та же граница, с теми же двумя общими рёбрами.
    CHECK(window.junction_end(path.first(1), path, 4, true, exit, pass->edges) == 4);
    CHECK_FALSE(window.following_passage(path, 3, shared, none, exit)); // Выход занят.
    CHECK_FALSE(window.following_passage(path, 4, none, none, exit));   // Совпадения пути нет.
    CHECK_FALSE(window.following_passage(path, 4, shared, none, none)); // На выходе нельзя ждать.
    for (std::size_t edge = 0; edge < 4; ++edge)
        CHECK_FALSE(window.following_passage(path, 4, shared, [edge](auto i) { return i == edge; }, exit));
}

TEST_CASE("A yielding robot can wait at a free junction outside the common route", "[junction-stall][group-passage]") {
    // A → P → L. Победитель идёт через L, у P отдельный боковой выезд B.
    Graph g;
    g.nodes = {{"A"}, {"P"}, {"L"}, {"B"}};
    g.edges = {{"AP",0,1,1}, {"PL",1,2,1}, {"PB",1,3,1}};
    const GrantWindow window(g, 1);
    constexpr std::array nodes{0U,1U,2U};
    const auto path = std::span(nodes);
    const auto free_p = [](auto index) { return index == 1; };
    CHECK(window.stage_before_group(path.first(1), path, 2, 1, free_p) == 1);
    CHECK(window.stage_before_group(path.first(1), path.first(2), 1, 1, free_p) == 1); // Перед журналом.
    CHECK(window.stage_before_group(path.first(1), path, 0, 1, free_p) == 0); // Ребро занято.
    CHECK(window.stage_before_group(path.first(1), path, 2, 0, free_p) == 0); // P нужна победителю.
    CHECK(window.stage_before_group(path.first(1), path, 2, 1, [](auto) { return false; }) == 0);
    CHECK(window.stage_before_group(path.first(2), path.subspan(1), 1, 1, free_p) == 0);
}

TEST_CASE("A yielding robot can use two clear edges without entering the common road", "[first-clear-passage]") {
    // До развилки X есть две точки. Дальше начинается проезд победителя.
    Graph graph;
    graph.nodes = {{"A"}, {"P"}, {"Q"}, {"X"}, {"B"}, {"C"}};
    graph.edges = {{"AP",0,1,1}, {"PQ",1,2,1}, {"QX",2,3,1}, {"XB",3,4,1}, {"XC",3,5,1}};
    const GrantWindow window(graph, 1);
    constexpr std::array nodes{0U, 1U, 2U, 3U, 4U};
    const auto path = std::span(nodes);
    CHECK(window.stage_before_group(path.first(1), path, 4, 2, [](auto) { return true; }) == 2);
    CHECK(window.stage_before_group(path.first(1), path, 4, 2, [](auto i) { return i == 1; }) == 1);
    CHECK(window.stage_before_group(path.first(1), path, 4, 2, [](auto) { return false; }) == 0);
    CHECK(window.stage_before_group(path.first(1), path, 4, 4, [](auto) { return true; }) == 3);
}

TEST_CASE("A new opposing arrival respects the promoted waiting robot", "[junction-stall][group-passage]") {
    std::array<PassageTiming, 2> pair{{
        {25'000, 10'000, {1, 10'000}, true}, {7'000, 11'000, {1, 3'000}, true}
    }};
    CHECK(first_stopped_pair(pair) == 1);         // Одинаковый балл, ближний быстрее.
    pair[0].rank = {2, 40'000};
    CHECK(first_stopped_pair(pair) == 0);         // Старшая заявка с доступным выходом.
    pair[0].can_go_first = false;
    CHECK(first_stopped_pair(pair) == 1);         // Повышенный балл не открывает занятый выезд.
    pair[1].can_go_first = false;
    CHECK_FALSE(first_stopped_pair(pair));
}

TEST_CASE("The common lane can begin before the first topological junction", "[junction-stall][group-passage]") {
    // C → R → M → L → Y. Робот напротив хочет закончить в R, развилка только в L.
    Graph g;
    g.nodes = {{"C"}, {"R"}, {"M"}, {"L"}, {"Y"}, {"A"}};
    g.edges = {{"CR",0,1,1}, {"RM",1,2,1}, {"ML",2,3,1}, {"LY",3,4,1}, {"AL",5,3,1}};
    const GrantWindow window(g, 1);
    constexpr std::array nodes{0U,1U,2U,3U,4U};
    const auto path = std::span(nodes);
    const auto exit = [](auto i) { return i == 4; };
    GrantWindow::PassageEdges lane;
    lane.set(1).set(2);
    CHECK_FALSE(window.is_junction(nodes[1]));
    CHECK(window.junction_end(path.first(1), path, 4, true, exit) == 0);
    CHECK(window.junction_end(path.first(1), path, 4, true, exit, lane) == 4);
    CHECK(window.junction_end(path.first(1), path, 3, true, exit, lane) == 0);
    lane.reset(1); // До разделяемого ребра есть отдельный подход, его пропускать нельзя.
    CHECK(window.junction_end(path.first(1), path, 4, true, exit, lane) == 0);
}

TEST_CASE("A blocked detour waits through the final State until the exit is released",
          "[blocked-detour][detour-arrival]") {
    using namespace std::chrono_literals;
    // От P прямо через X либо назад через S и R к занятому Y.
    Graph g{.map_id = "test", .version = 1};
    enum : std::uint32_t { S, P, X, E, R, Y, G, Z };
    g.nodes = {{"S"}, {"P"}, {"X"}, {"E"}, {"R"}, {"Y"}, {"G"}, {"Z"}};
    g.edges = {{"SP", S, P, 3}, {"PX", P, X, 4}, {"XG", X, G, 10}, {"XE", X, E, 5},
               {"PS", P, S, 3}, {"SR", S, R, 6}, {"RY", R, Y, 4}, {"YG", Y, G, 3}, {"YZ", Y, Z, 2}};
    const TimedDetourPlanner planner(g, 1);
    const ProtectedRoute base{"A", "A/s0", "test", 1, {S, P}, {0}, 1};
    const ProtectedRoute wanted{"A", "A/s0", "test", 1, {S, P, X, G}, {0, 1, 2}, 1};
    const routing::Route via{{P, S, R, Y, G}, {4, 5, 6, 7}, 16};
    std::array held{ProtectedRoute{"B", "B/s0", "test", 1, {X, E}, {3}}, route("C", Y)};
    const DetourOrder order{1, 1};
    DetourObservation state{.fresh = true, .progress = ForecastProgress{0, 1.0, 351},
                            .moving_order = order, .confirmed_exit_edges = 1};
    DetourTiming timing{planner, [&](const auto& peer) {
        return peer.robot == "B" ? state : DetourObservation{};
    }, {}};
    std::optional<DetourReview> review;
    const auto waiting = [&](bool safe = true) {
        return FixedRouteGate::wait_before_detour(base, wanted, via, 2, held, timing, review,
                                                  [&](auto) { return safe; }) != nullptr;
    };
    REQUIRE(waiting());
    REQUIRE(review);
    const auto deadline = review->until;
    REQUIRE(deadline == timing.tick + 5851ms);
    // На стенде в 12:30:13.404 движение закончилось, но lastNodeId ещё X.
    timing.tick += 4935ms;
    state = {.confirmed_exit_edges = 1, .arrival = DetourObservation::Arrival{4935, order}};
    SECTION("arrival with or without a separate stop") {
        if (GENERATE(false, true)) CHECK(waiting());
        // Через 101 мс пришёл узел E. До снятия резерва X ещё занят.
        timing.tick += 101ms;
        state.arrival->state_at_ms += 101;
        REQUIRE(waiting());
        CHECK(review->until == deadline);
        held[0].reached = 1;
        CHECK_FALSE(waiting());
    }
    SECTION("the last State cannot create or renew a wait") {
        REQUIRE(waiting());
        timing.tick = deadline;
        CHECK_FALSE(waiting());
        review.reset();
        CHECK_FALSE(waiting());
    }
    SECTION("a real pause or stale order does not imply arrival") {
        state.arrival.reset();
        CHECK_FALSE(waiting());
        state.arrival = DetourObservation::Arrival{4935, {1, 0}};
        CHECK_FALSE(waiting());
    }
    SECTION("only an exit from X counts") {
        held[0].nodes = {P, X};
        held[0].edges = {1};
        CHECK_FALSE(waiting());
    }
    SECTION("conditions change while the exit is pending") {
        CHECK_FALSE(waiting(false));
        held[1] = route("C", Z);
        CHECK_FALSE(waiting());
    }
}

TEST_CASE("A claim beyond the grant changes only a costly reversal with time to spare",
          "[contested-turn][blocked-detour]") {
    using namespace std::chrono_literals;
    // Прямо P–X–G. Назад P–S–R–Y–G, навстречу заявлено G–Y.
    // До R ехать 13 с. Сосед подтвердил X–E за 12 с плюс запас 0,5 с.
    Graph g{.map_id = "yard", .version = 1};
    enum : std::uint32_t { S, P, X, E, R, Y, G, B };
    g.nodes = {{"S"}, {"P"}, {"X"}, {"E"}, {"R"}, {"Y"}, {"G"}, {"B"}};
    g.edges = {{"SP", S, P, 6}, {"PX", P, X, 4}, {"XG", X, G, 3}, {"XE", X, E, 12},
               {"PS", P, S, 6}, {"SR", S, R, 7}, {"RY", R, Y, 6}, {"YG", Y, G, 7}, {"BP", B, P, 1}};
    const TimedDetourPlanner planner(g, 1);
    ProtectedRoute base{"A", "A/s0", "yard", 1, {S, P}, {0}, 1};
    ProtectedRoute wanted{"A", "A/s0", "yard", 1, {S, P, X, G}, {0, 1, 2}, 1};
    const routing::Route via{{P, S, R, Y, G}, {4, 5, 6, 7}, 26};
    std::array held{ProtectedRoute{"B", "B/s0", "yard", 1, {X, E}, {3}}};
    DetourObservation state{.moving_order = DetourOrder{1, 2}, .confirmed_exit_edges = 1};
    DetourTiming timing{planner, [&](const auto&) { return state; }, {}};
    std::optional<DetourReview> review;
    const auto hold = [&](std::optional<std::size_t> edge) {
        return FixedRouteGate::wait_before_detour(base, wanted, via, 1, held, timing, review,
                                                  [](auto) { return true; }, edge);
    };
    SECTION("a tie, a slower exit or no current opponent keeps the detour") {
        CHECK_FALSE(hold(std::nullopt));
        CHECK_FALSE(hold(1));
        CHECK_FALSE(hold(via.edges.size()));
        state.fresh = true;
        state.progress = ForecastProgress{0, 1.0, 500};
        CHECK_FALSE(hold(3));
        state.progress->incoming_remaining = 501;
        CHECK_FALSE(hold(3));
        state.progress->incoming_remaining = 499;
        REQUIRE(hold(3));
        CHECK(review->until == timing.tick + 12999ms);
    }
    SECTION("no reversal, a cheap alternative or a different map cannot start a wait") {
        base.nodes.front() = wanted.nodes.front() = B;
        base.edges.front() = wanted.edges.front() = 8;
        CHECK_FALSE(hold(3));
        base.nodes.front() = wanted.nodes.front() = S;
        base.edges.front() = wanted.edges.front() = 0;
        held[0].version = 2;
        CHECK_FALSE(hold(3));
        held[0].version = 1;
        g.edges[2].length = 12; // Разница ровно 10 с.
        const TimedDetourPlanner other(g, 1);
        DetourTiming updated{other, timing.observe, {}};
        CHECK_FALSE(FixedRouteGate::wait_before_detour(base, wanted, via, 1, held, updated,
                                                      review, [](auto) { return true; }, 3));
        CHECK_FALSE(review);
    }
    SECTION("an extension, an old state and a new attempt cannot buy more time") {
        REQUIRE(hold(3));
        const auto until = review->until;
        timing.tick += 1s;
        ++state.moving_order->revision;
        REQUIRE(hold(3));
        CHECK(review->until == until);
        --state.moving_order->revision;
        CHECK_FALSE(hold(3));
        ++state.moving_order->revision;
        held[0].key = "B/retry";
        CHECK_FALSE(hold(3));
        held[0].key = "B/s0";
        held[0].reached = 1; // Только после выхода пересчитываем выдачу обычным путём.
        CHECK_FALSE(hold(3));
    }
    SECTION("the original deadline and a previously agreed queue are respected") {
        DetourWait wait{base.key, "B", "B/s0", 0, timing.tick + 8s, "exit"};
        wait.confirmed_exit = true;
        wait.blocker_order = state.moving_order;
        timing.waiting = &wait;
        wait.queue.emplace();
        CHECK_FALSE(hold(3));
        wait.queue.reset();
        REQUIRE(hold(3));
        CHECK(review->until == wait.until);
        timing.tick = wait.until;
        CHECK_FALSE(hold(3));
    }
}

TEST_CASE("A blocked stop between junctions needs the first open exit", "[pocket-exit]") {
    // Малый стенд. AMR 02 едет из F через X в P. AMR 01 должен освободить P.
    Graph g;
    g.nodes = {{"A"}, {"X"}, {"P"}, {"J"}, {"K"}, {"B"}, {"G"}, {"F"}};
    g.edges = {{"AX",0,1,4},{"XA",1,0,4},{"FX",7,1,6},{"XP",1,2,4},{"PX",2,1,4},
               {"PJ",2,3,4},{"JP",3,2,4},{"JK",3,4,4},{"KJ",4,3,4},{"JB",3,5,4},{"BG",5,6,4}};
    GrantWindow window(g, 1);
    const std::array<std::uint32_t, 8> path{0,1,2,3,4,3,5,6};
    const auto issued = std::span(path).first(1);
    const auto none = [](auto) { return false; };
    const auto exit = [](auto i) { return i == 4; };
    const auto near = [](auto i) { return i == 2 || i == 4; };

    // Сохраняем короткую base, если в P можно ждать.
    CHECK(window.junction_end(issued, path, 4, true, near) == 2);
    CHECK_FALSE(window.through_passage(path, 4, none, near));

    // Без разрешения до K нельзя останавливаться ни в P, ни на J.
    REQUIRE(window.junction_end(issued, path, 4, true, exit) == 0);
    const auto pass = window.through_passage(path, 4, none, exit);
    REQUIRE(pass);
    CHECK(pass->end == 4);
    CHECK(window.junction_end(issued, path, 4, true, exit, pass->edges) == 4);
    CHECK_FALSE(window.through_passage(path, 3, none, exit));
    CHECK_FALSE(window.through_passage(path, 4, none, none));

    // Встречная заявка на пути или сразу за K отменяет сквозную выдачу.
    for (std::size_t edge = 0; edge <= 4; ++edge)
        CHECK_FALSE(window.through_passage(path, 4, [edge](auto i) { return i == edge; }, exit));
    // Если K закрыт, нельзя проехать K → J и выбрать дальнюю остановку за петлёй.
    CHECK_FALSE(window.through_passage(path, 7, none, [](auto i) { return i == 6; }));
}

TEST_CASE("Changing a clear tail must justify the extra return along base",
          "[return-cost][remaining-detour]") {
    Graph g;
    g.map_id = "test";
    g.version = 1;
    g.nodes = {{"A"}, {"B"}, {"C"}, {"D"}, {"G"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    // A → B → C пройдено. Назад C → B занимает 2 с, B → A ещё 5 с.
    // Скорость обратного ребра отличается от скорости на пути сюда.
    g.edges = {{"AB", 0, 1, 2.5}, {"BC", 1, 2, 2}, {"CB", 2, 1, 2},
               {"BA", 1, 0, 2.5, 0.5}, {"AG", 0, 4, 1}, {"CD", 2, 3, 5},
               {"DG", 3, 4, 7}, {"BD", 1, 3, 2}};
    const ProtectedRoute base{"R", "R/s0", "test", 1, {0, 1, 2}, {0, 1}, 2};
    auto wanted = base;
    wanted.nodes.insert(wanted.nodes.end(), {3, 4});
    wanted.edges.insert(wanted.edges.end(), {5, 6});
    std::vector<TrafficOccupant> fleet{{"R", "test", "C", true, true}};
    bool change = false;
    SECTION("saving four seconds does not justify seven seconds back") {}
    SECTION("equal saving keeps the current path") { g.edges[5].cost = 3; }
    SECTION("a larger gain pays for the return") { g.edges[5].cost = 4; change = true; }
    SECTION("both routes already go back to B") {
        wanted.nodes.insert(wanted.nodes.begin() + 3, 1);
        wanted.edges[2] = 7;
        wanted.edges.insert(wanted.edges.begin() + 2, 2);
        // Пять секунд до A. Общие C → B не входят в порог.
        SECTION("three seconds saved") {}
        SECTION("six seconds saved") { g.edges[7].cost = 3; change = true; }
    }
    SECTION("the only free route remains available") {
        fleet.push_back({"S", "test", "D", true, false});
        change = true;
    }
    routing::Router router(g, 1.0);
    const auto result = FixedRouteGate{}.plan_extension(g, fleet, std::span(&base, 1), wanted,
        [](auto) { return true; }, &router, nullptr, false, nullptr, false, {}, true);
    REQUIRE(result.granted);
    REQUIRE(result.detour.has_value() == change);
    if (change) {
        CHECK(result.detour->nodes == std::vector<std::uint32_t>{2, 1, 0, 4});
        CHECK(result.detour->seconds == 8.0); // Обратные рёбра уже входят в расчёт.
    } else {
        CHECK(result.released_nodes == wanted.nodes.size());
    }
}
