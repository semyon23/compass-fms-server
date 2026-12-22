#include "traffic/GroupPassage.hpp"
#include "traffic/LinkedPassages.hpp"
#include "traffic/RouteEvaluation.hpp"
#include "traffic/FixedRouteGate.hpp"

#include <array>
#include <catch2/catch_test_macros.hpp>

using namespace traffic;

TEST_CASE("A confirmed approach can change the first departure without granting the approach",
          "[departure-impact][group-passage]") {
    // A и B встречаются на X–Y. C подойдёт к J на выезде B.
    // За J путь C продолжается далеко, но на время разъезда это не влияет.
    Graph graph{.map_id = "local"};
    graph.nodes = {{"A",-2,0}, {"X",0,0}, {"Y",2,0}, {"Z",4,0}, {"P",8,0},
                   {"B",2,2}, {"J",0,-1}, {"F",0,-2}, {"C",-6,-1}, {"D",6,-1}, {"E",90,-1}};
    graph.edges = {{"AX",0,1,2}, {"XY",1,2,2}, {"YZ",2,3,2}, {"ZP",3,4,4},
                   {"BY",5,2,2}, {"YX",2,1,2}, {"XJ",1,6,1}, {"JF",6,7,1},
                   {"CJ",8,6,6}, {"JD",6,9,6}, {"DE",9,10,84}};
    const GrantWindow window(graph, 1.0);
    std::array<TrafficOccupant, 3> fleet{{
        {"a","local","A",true,true,0.1}, {"b","local","B",true,true,0.1},
        {"c","local","C",false,true,0.1}}};
    constexpr std::array a{0U,1U,2U,3U,4U}, b{5U,2U,1U,6U,7U};
    constexpr std::array c{8U,6U,9U,10U};
    constexpr std::array ea{0U,1U,2U,3U}, eb{4U,5U,6U,7U};
    constexpr std::array ec{8U,9U,10U};
    const std::array paths{
        StoppedPassage{a, {}, {}, true, false, ea, 1, false, "a"},
        StoppedPassage{b, {}, {}, true, false, eb, 1, false, "b"},
        StoppedPassage{c, {}, {}, false, false, ec, 1, true, "c"}};
    const std::array<PassageTiming, 3> bids{{
        {0, 0, {1, 0}, true}, {0, 0, {1, 0}, true}, {0, 0, {1, 40'000}, false}}};
    constexpr std::array<std::size_t, 3> exits{4, 4, 0};
    const auto pick = [&](std::optional<Time> eta) {
        return first_checked_departure(window, {graph, fleet}, bids, paths, exits,
            [&](auto i) { CHECK(i == 2); return eta; });
    };
    CHECK(pick({}) == 0);         // Без State сравниваем A и B.
    CHECK(pick(4'000) == 1);      // B успевает освободить J для C.
    CHECK(pick(60'000) == 0);     // C будет далеко после обоих выездов.
    // В обратном порядке перечисления первым остаётся B.
    constexpr std::array<std::size_t, 3> other_exits{0, 4, 4};
    CHECK(first_checked_departure(window, {graph, fleet}, std::array{bids[2], bids[1], bids[0]},
        std::array{paths[2], paths[1], paths[0]}, other_exits,
        [](auto) { return 4'000; }) == 1);
    // Если A остановится на P, C уже не пересечёт P. Сначала пропускаем B.
    constexpr std::array via_p{8U, 4U, 9U};
    graph.nodes[8] = {"C", 8, 6};
    graph.nodes[9] = {"D", 8, -6};
    graph.edges[8] = {"CP", 8, 4, 6};
    graph.edges[9] = {"PD", 4, 9, 6};
    auto alternative = paths;
    alternative[2].nodes = via_p;
    alternative[2].edges = std::span(ec).first(2);
    const GrantWindow changed(graph, 1.0);
    CHECK(first_checked_departure(changed, {graph, fleet}, bids, alternative, exits,
        [](auto) { return 4'000; }) == 1);
    fleet[2].radius.reset();
    CHECK(first_checked_departure(changed, {graph, fleet}, bids, alternative, exits,
        [](auto) { return 4'000; }) == 0); // Без габаритов не делаем прогноз.
}

TEST_CASE("Approach time offsets a conflict only once", "[departure-impact][group-passage]") {
    DepartureSchedule plan;
    plan.drive = {10'000, 6'000, 12'000};
    plan.available[2] = 4'000;
    plan.release[0][1] = 9'000;
    plan.release[0][2] = 8'000;
    plan.release[1][2] = 5'000;
    plan.approach[1][2] = 6'000;
    DepartureSchedule::Times start;
    constexpr std::array<std::size_t, 3> order{0, 1, 2};
    // C подходит за 6 с. Оба ограничения разрешают начать через 8 с.
    CHECK(plan.evaluate(order, start) == PassageScore{20'000, 13'000});
    CHECK(start[2] == 8'000);
    // Готовность через 12 с не создаёт ещё 12 с простоя.
    plan.available[2] = 12'000;
    CHECK(plan(order) == PassageScore{24'000, 9'000});
}

TEST_CASE("A departure waits for the last blocking predecessor", "[departure-order][group-passage]") {
    // A задерживает B на 4 с. Для C нужны оба выезда. Считаем от старта
    // каждого предшественника. Одновременные задержки не складываем.
    DepartureSchedule plan;
    plan.drive = {12'000, 10'000, 5'000};
    plan.release[0][1] = 4'000;
    plan.release[0][2] = 9'000;
    plan.release[1][2] = 7'000;
    constexpr std::array<std::size_t, 3> abc{0, 1, 2};
    CHECK(plan(abc) == PassageScore{16'000, 15'000});
    plan.release[0][1] = 0;
    CHECK(plan(abc) == PassageScore{14'000, 9'000});
    plan.release[1][2] = kForever;
    CHECK(plan(abc).first == kForever);
}

TEST_CASE("A departure needs a common lane at the entry", "[departure-order][group-passage]") {
    // Два независимых въезда в одной группе. Их связывает третья заявка.
    Graph graph{.map_id = "local"};
    graph.nodes = {{"A", 0, 0}, {"B", 2, 0}, {"C", 4, 0}, {"D", 6, 0}};
    graph.edges = {{"AB", 0, 1, 2}, {"CD", 2, 3, 2}};
    const GrantWindow window(graph, 1.0);
    const std::array<TrafficOccupant, 2> fleet{{{"a", "local", "A"}, {"b", "local", "C"}}};
    constexpr std::array ab{0U, 1U}, cd{2U, 3U};
    constexpr std::array ea{0U}, eb{1U};
    const std::array paths{
        StoppedPassage{ab, {}, {}, true, false, ea, 0, false, "a"},
        StoppedPassage{cd, {}, {}, true, false, eb, 0, false, "b"}};
    CHECK_FALSE(departure_schedule(window, {graph, fleet}, paths));
}

TEST_CASE("Passage order accounts for all arrivals", "[group-passage]") {
    // №6 can clear before №9 arrives. №7 may approach while №6 crosses.
    std::array<PassageTiming, 4> requests{{
        {8'000, 14'000, {1, 200}, true},
        {20'000, 8'000, {1, 0}, true},
        {44'000, 8'000, {1, 0}, true},
        {41'000, 13'000, {1, 0}, true},
    }};
    CHECK(first_passage(requests) == 0);

    // №9 now reaches the entry ahead of №6 and can clear it first.
    requests[3].entry = 3'000;
    CHECK(first_passage(requests) == 3);

    // Occupied exit makes №9 ineligible for first place despite arrival.
    requests[3].can_go_first = false;
    CHECK(first_passage(requests) == 0);
}

TEST_CASE("Nearly equal passage times favour the aged request", "[group-passage]") {
    std::array<PassageTiming, 3> requests{{
        {0, 7'000, {1, 0}, true},
        {250, 7'000, {2, 30'000}, true},
        {0, 7'000, {1, 0}, false},
    }};
    CHECK(first_passage(requests) == 1);

    // No ordering grants motion when each first exit fails the hard checks.
    for (auto& request : requests) request.can_go_first = false;
    CHECK_FALSE(first_passage(requests));
}

TEST_CASE("Following compares both orders through a merge", "[following-passage]") {
    Graph graph;
    graph.nodes.resize(4);
    graph.edges = {{"AX", 0, 2, 12}, {"BX", 1, 2, 2}, {"XY", 2, 3, 4}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array a{0U, 2U, 3U}, b{1U, 2U, 3U};
    constexpr std::array ea{0U, 2U}, eb{1U, 2U};
    const IntersectionApproach far{a, ea, 0}, near{b, eb, 0};
    const std::array ranks{GrantRank{1, 0}, GrantRank{1, 0}};
    CHECK(first_following_approach(window, {far, near}, ranks) == 1);
    CHECK(first_following_approach(window, {near, far}, ranks) == 0);
}

// Две машины едут к одной станции за пределами ближайшей выдачи.
// Тот, кто может освободить чужую цель, получает проверенный выход первым.
TEST_CASE("A group can clear a passage before reaching a shared station", "[group-progress]") {
    Graph graph;
    graph.nodes.resize(15);
    const GrantWindow window(graph, 1.0);
    constexpr std::array visitor{0U, 2U, 3U, 4U, 5U, 6U, 7U};
    constexpr std::array park{1U, 2U, 3U, 4U, 5U, 6U, 7U};
    constexpr std::array inbound{8U, 3U, 2U, 0U};
    constexpr std::array cross{9U, 4U, 3U, 8U, 10U};
    std::array requests{
        StoppedPassage{park, {12, 300'000}, GrantWindow::PassageEdges{0b1111}, true},
        StoppedPassage{visitor, {1, 10}, GrantWindow::PassageEdges{0b1111}, true},
        StoppedPassage{inbound, {1, 0}, GrantWindow::PassageEdges{0b111}, true},
        StoppedPassage{cross, {1, 0}, GrantWindow::PassageEdges{0b0010}, false},
    };

    // Станция 7 пока закрыта. После общей полосы можно остановиться на узле 6.
    auto stop = [](std::size_t robot, std::size_t i) { return robot < 2 && i == 5; };
    const auto selected = first_stopped_exit(window, requests, stop);
    REQUIRE(selected.has_value());
    CHECK(selected->member == 1);
    CHECK(selected->edges == 5);

    std::swap(requests[0], requests[1]);
    const auto reversed = first_stopped_exit(window, requests, stop);
    REQUIRE(reversed.has_value());
    CHECK(reversed->member == 0);

    requests[0].ready = false;
    const auto only_confirmed = first_stopped_exit(window, requests, stop);
    REQUIRE(only_confirmed.has_value());
    CHECK(only_confirmed->member == 1);

    const auto blocked = [](std::size_t, std::size_t) { return false; };
    CHECK_FALSE(first_stopped_exit(window, requests, blocked));
}

// Отказ первой точки сам по себе не закрывает ближайший проезд.
// Отдельный встречный участок за выходом остаётся в horizon.
TEST_CASE("A passage ends before a second independent conflict", "[group-progress]") {
    Graph graph;
    graph.nodes.resize(18);
    const GrantWindow window(graph, 1.0);
    constexpr std::array path{0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 9U, 10U, 11U, 12U, 13U, 14U};
    const GrantWindow::PassageEdges shared{0b10000011};
    CHECK(window.shared_exit(path, 8, shared, [](auto i) { return i == 6; }) == 6);
    CHECK(window.shared_exit(path, 8, shared, [](auto i) { return i == 8; }) == 0);
    CHECK(window.shared_exit(path, 4, shared, [](auto i) { return i == 6; }) == 0);
}

TEST_CASE("Only a confirmed leader gets an immediate exit in an opposing group", "[opposing-exit-grant][group-passage]") {
    Graph graph;
    graph.nodes.resize(10);
    const GrantWindow window(graph, 1.0);
    constexpr std::array lead{0U, 2U, 3U, 4U, 5U};
    constexpr std::array near{1U, 3U, 2U, 6U};
    constexpr std::array far{7U, 3U, 2U, 8U, 9U};
    const GrantWindow::PassageEdges shared{0b10};
    const std::array<PassageTiming, 3> timings{{
        {0, 6'000, {1, 0}, true}, {500, 7'000, {1, 0}, false}, {2'000, 6'000, {1, 0}, false},
    }};
    std::array approaches{
        StoppedPassage{lead, timings[0].rank, shared, true},
        StoppedPassage{near, timings[1].rank, shared, true},
        StoppedPassage{far, timings[2].rank, shared, false},
    };
    const auto can_stop = [](std::size_t member, std::size_t i) { return member == 0 && i == 3; };
    const auto confirmed = plan_opposing_passage(window, timings, approaches, can_stop);
    REQUIRE(confirmed);
    CHECK(confirmed->member == 0);
    CHECK(confirmed->edges == 3);
    CHECK(confirmed->shared == shared);

    // У будущего участника есть место в расчёте очереди. Решение о выдаче ждёт его State.
    approaches[0].ready = false;
    const auto future = plan_opposing_passage(window, timings, approaches, can_stop);
    REQUIRE(future);
    CHECK(future->member == 0);
    CHECK_FALSE(future->shared.any());
}

TEST_CASE("Rank only the passage to the first safe exit", "[group-base][group-passage]") {
    // A–X–Y–P–E и B–Y–X–F. За выездом P остаётся 50 метров до E.
    Graph graph;
    graph.nodes.resize(7);
    graph.edges = {{"AX", 0, 2, 1}, {"XY", 2, 3, 2}, {"YP", 3, 4, 1}, {"PE", 4, 5, 50},
                   {"BY", 1, 3, 1}, {"YX", 3, 2, 2}, {"XF", 2, 6, 2}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array a{0U, 2U, 3U, 4U, 5U};
    constexpr std::array b{1U, 3U, 2U, 6U};
    constexpr std::array ea{0U, 1U, 2U, 3U};
    constexpr std::array eb{4U, 5U, 6U};
    const GrantWindow::PassageEdges lane{0b10};
    std::array<PassageTiming, 2> timing{{
        {1'000, 53'000, {1, 5'000}, true}, {1'000, 4'000, {1, 0}, true},
    }};
    std::array group{
        StoppedPassage{a, timing[0].rank, lane, true, false, ea, 1, true},
        StoppedPassage{b, timing[1].rank, lane, true, false, eb, 1, true},
    };
    const auto clear = [](auto, auto) { return true; };
    // При сравнении до цели B выигрывал из-за длинного хвоста P–E.
    REQUIRE(first_stopped_pair(timing) == 1);
    const auto pick = plan_opposing_passage(window, timing, group, clear);
    REQUIRE(pick);
    CHECK(pick->member == 0);
    CHECK(pick->edges == 3); // A получает только A–X–Y–P.
    CHECK(pick->shared == lane);

    // За P путь может быть закрыт. Важно, что до P можно доехать и встать.
    timing[0].can_go_first = false;
    const auto partial = plan_opposing_passage(window, timing, group, clear);
    REQUIRE(partial);
    CHECK(partial->member == 0);
    CHECK(partial->edges == 3);

    // Без подтверждения остановки нельзя воспользоваться этим выездом.
    group[0].ready = false;
    const auto pending = plan_opposing_passage(window, timing, group, clear);
    REQUIRE(pending);
    CHECK(pending->member == 1);
}

TEST_CASE("A detour and the current route compete for the same passage", "[alternate-group-passage]") {
    Graph graph;
    graph.map_id = "test";
    graph.version = 1;
    graph.nodes = {{"A"}, {"J"}, {"B"}, {"D"}, {"G"}, {"P"}, {"R"}, {"S"}, {"Q"}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    // A–S–G закрыт. Объезд через J и B пересекается со встречным P–B–J–A.
    graph.edges = {{"AJ",0,1,1}, {"JB",1,2,1}, {"BD",2,3,1}, {"DG",3,4,1},
                   {"PB",5,2,1}, {"BJ",2,1,1}, {"JA",1,0,1}, {"AR",0,6,1},
                   {"AS",0,7,1}, {"SG",7,4,1}, {"JQ",1,8,1}};
    const GrantWindow window(graph, 1.0);
    const FixedRouteGate gate;
    const std::array<TrafficOccupant, 3> fleet{{
        {"detour", "test", "A", true, true}, {"main", "test", "P", true, true},
        {"parked", "test", "S", true, false},
    }};
    const ProtectedRoute base_a{"detour", "a/s0", "test", 1, {0}, {}, 0};
    const ProtectedRoute base_b{"main", "b/s0", "test", 1, {5}, {}, 0};
    const ProtectedRoute direct{"detour", "a/s0", "test", 1, {0, 7, 4}, {8, 9}, 0};
    const ProtectedRoute alternate{"detour", "a/s0", "test", 1, {0, 1, 2, 3, 4}, {0, 1, 2, 3}, 0};
    const ProtectedRoute main{"main", "b/s0", "test", 1, {5, 2, 1, 0, 6}, {4, 5, 6, 7}, 0};
    const std::array alternate_ids{std::string("A"), std::string("J"), std::string("B"),
                                   std::string("D"), std::string("G")};
    const std::array main_ids{std::string("P"), std::string("B"), std::string("J"),
                              std::string("A"), std::string("R")};
    const auto alternate_mask = opposing_passage_edges(alternate_ids, main_ids);
    const auto main_mask = opposing_passage_edges(main_ids, alternate_ids);
    const std::array group{
        StoppedPassage{alternate.nodes, {2, 30'000}, alternate_mask, true},
        StoppedPassage{main.nodes, {3, 0}, main_mask, true},
    };
    const std::array routes{&alternate, &main};
    std::array held{base_a, base_b};
    REQUIRE_FALSE(gate.check(graph, fleet, held, direct).granted);
    REQUIRE_FALSE(gate.check(graph, fleet, held, main).granted); // A пока занят.
    REQUIRE(gate.check(graph, fleet, held, alternate).granted);

    const auto prefix = [&](std::size_t member, std::size_t edges) {
        auto route = *routes[member];
        route.nodes.resize(edges + 1);
        route.edges.resize(edges);
        return route;
    };
    auto occupants = std::vector(fleet.begin(), fleet.end());
    const auto choose = [&] {
        return first_stopped_exit(window, group, [&](std::size_t member, std::size_t edges) {
            return gate.check(graph, occupants, held, prefix(member, edges)).granted;
        });
    };

    SECTION("the detour receives only the exit from the shared passage") {
        const auto first = choose();
        REQUIRE(first);
        REQUIRE(first->member == 0);
        REQUIRE(first->edges == 3); // A–J–B–D. G остаётся в horizon.
        held[0] = prefix(first->member, first->edges);
        CHECK_FALSE(gate.check(graph, occupants, held, main).granted);

        held[0].reached = first->edges; // Подтверждён выезд в D.
        occupants[0].node = "D";
        CHECK(gate.check(graph, occupants, held, main).granted);
    }

    SECTION("an occupied exit keeps both robots outside the passage") {
        occupants.push_back({"at-exit", "test", "D", true, false});
        CHECK_FALSE(choose());
    }

    SECTION("the current route goes first if it has a free branch") {
        occupants.push_back({"at-exit", "test", "D", true, false});
        // Сосед может выехать через J–Q. Проезжать через занятый A ему не нужно.
        const ProtectedRoute branch{"main", "b/s0", "test", 1, {5, 2, 1, 8}, {4, 5, 10}, 0};
        const std::array branch_ids{std::string("P"), std::string("B"), std::string("J"), std::string("Q")};
        const std::array choices{
            StoppedPassage{alternate.nodes, {2, 30'000}, opposing_passage_edges(alternate_ids, branch_ids), true},
            StoppedPassage{branch.nodes, {1, 0}, opposing_passage_edges(branch_ids, alternate_ids), true},
        };
        const auto first = first_stopped_exit(window, choices, [&](std::size_t member, std::size_t edges) {
            if (member == 0) return gate.check(graph, occupants, held, prefix(member, edges)).granted;
            return edges == branch.edges.size() && gate.check(graph, occupants, held, branch).granted;
        });
        REQUIRE(first);
        CHECK(first->member == 1);
        CHECK(first->edges == branch.edges.size());
    }
}

TEST_CASE("Only confirmed crossings count once at a waiting boundary",
          "[passage-priority][grant-priority]") {
    const ProtectedRoute path{"me","job","map",1,{0,1,2},{0,1}};
    std::map<std::string, ProtectedRoute> held{{"A", {"A","a","map",1,{9,1,3},{7,8}}}};
    auto& a = held.at("A");
    GrantWait wait;
    wait.observe({0,1,0}, true, {}, 1);
    // В резерве есть узел 1. Робот ещё не доехал до него.
    wait.observe_blocker(path, a);
    a.reached = 1;
    wait.confirm_passage(held);
    CHECK_FALSE(wait.passed("A"));
    for (int i = 0; i < 10; ++i) {
        wait.observe_blocker(path, a);
        wait.confirm_passage(held);
    }
    CHECK(wait.credit(1).passed == 0);
    SECTION("advancement, duplicate reports and another robot") {
        a.reached = 2;
        wait.confirm_passage(held);
        REQUIRE(wait.passed("A"));
        // Другой заказ того же робота не даёт второй голос.
        auto& next = held["A"] = {"A","again","map",1,{1,4},{8}};
        wait.observe_blocker(path, next);
        next.reached = 1;
        wait.confirm_passage(held);
        CHECK(wait.credit(1).passed == 1);
        held["B"] = {"B","b","map",1,{1,4},{8}};
        wait.observe_blocker(path, held.at("B"));
        held.at("B").reached = 1;
        wait.confirm_passage(held);
        CHECK(wait.credit(1).passed == 2);
        // ACK на той же границе сохраняет историю. Смена узла очищает её.
        wait.observe({0,1,0}, false, {}, 1);
        CHECK(wait.credit(1).passed == 2);
        wait.observe({0,1,1}, true, {}, 1);
        CHECK(wait.credit(1).passed == 0);
    }
    SECTION("another stream, step, attempt or order cannot prove departure") {
        auto check = [&](auto pos, auto epoch) {
            auto copy = wait;
            copy.observe(pos, true, {}, epoch);
            copy.confirm_passage(held);
            CHECK_FALSE(copy.passed("A"));
        };
        a.reached = 2;
        check(GrantWait::Position{0,1,0}, 2);
        check(GrantWait::Position{1,1,0}, 1);
        check(GrantWait::Position{0,2,0}, 1);
        a.key = "replacement";
        check(GrantWait::Position{0,1,0}, 1);
    }
}

TEST_CASE("Repeated yielding can only reorder feasible equal-priority departures",
          "[passage-priority][group-passage]") {
    std::array bids{
        PassageTiming{0,0,{1,0},true,PassageCredit{1,0}},
        PassageTiming{0,0,{1,3000},true,PassageCredit{1,1}}};
    std::array<PassageScore,2> cost{{{10000,5000},{12500,5000}}};
    std::vector<std::size_t> order;
    const auto pick = [&] {
        return rank_passage_orders(bids, [&](auto seq) { return cost[seq.front()]; }, &order);
    };
    REQUIRE(pick() == 1);
    CHECK(order == std::vector<std::size_t>{1,0});
    SECTION("no confirmed passage") { bids[1].credit->passed = 0; CHECK(pick() == 0); }
    SECTION("exit blocked") { bids[1].can_go_first = false; CHECK(pick() == 0); }
    SECTION("second departure impossible") { cost[1] = {kForever,kForever}; CHECK(pick() == 0); }
    SECTION("higher priority") { bids[0].credit->priority = 2; CHECK(pick() == 0); }
    SECTION("higher effective rank") { bids[0].rank.score = 2; CHECK(pick() == 0); }
    SECTION("a forecast is not a waiting robot") { bids[1].credit.reset(); CHECK(pick() == 0); }
    SECTION("large group loss") { cost[1].first = 20000; CHECK(pick() == 0); }
    SECTION("the other entrance faces a second pass") {
        bids[0].credit = PassageCredit{1,1,true};
        CHECK(pick() == 0);
    }
}

TEST_CASE("Only the entrance to the first shared lane may follow a chain of junctions",
          "[junction-lane][group-passage]") {
    // A → X → Y → P → J → Q. В P начинается полоса P → J.
    Graph graph;
    graph.nodes.resize(9);
    graph.edges = {{"AX",0,1,1}, {"XY",1,2,1}, {"YP",2,3,1}, {"PJ",3,4,1}, {"JQ",4,5,1},
                   {"PY",3,2,1}, {"BX",6,1,1}, {"YC",2,7,1}, {"DJ",8,4,1}};
    const GrantWindow window(graph, 1.0);
    constexpr std::array nodes{0U,1U,2U,3U,4U,5U};
    const auto path = std::span(nodes);
    const auto exit = [](auto i) { return i == 5; };
    GrantWindow::PassageEdges lane;
    lane.set(3);
    CHECK(window.shared_exit(path, 5, lane, exit) == 5);
    CHECK(window.shared_exit(path, 4, lane, exit) == 0);
    CHECK(window.shared_exit(path, 5, lane, [](auto) { return false; }) == 0);
    CHECK(window.junction_end(path.first(1), path, 5, false, exit, lane) == 5);
    CHECK(window.junction_end(path.first(2), path.subspan(1), 4, false,
        [](auto i) { return i == 4; }, lane >> 1) == 0); // Ещё в пути.
    // Возврат с P на Y не освобождает перекрёсток. C за возвратом не подходит.
    constexpr std::array back{0U,1U,2U,3U,2U,7U};
    CHECK(window.shared_exit(back, 5, lane, exit) == 0);
    graph.edges.pop_back();
    graph.edges.pop_back(); // Y стала обычной точкой. До P есть отдельный подход.
    const GrantWindow separate(graph, 1.0);
    CHECK(separate.shared_exit(path, 5, lane, exit) == 0);
    CHECK(separate.junction_end(path.first(1), path, 5, false, [](auto) { return true; }, lane) == 2);
}

TEST_CASE("Separate approaches end before the first common node, not on it", "[linked-passages][group-passage]") {
    Graph g{.map_id = "plant", .version = 31};
    g.nodes = {{"A",-6,0}, {"P",-4,0}, {"Q",-2,0}, {"X",0,0}, {"Y",2,0}, {"B",0,-4},
               {"R",0,-2}, {"T",2,2}, {"U",4,0}, {"V",6,0}, {"W",8,0}};
    g.edges = {{"AP",0,1}, {"PQ",1,2}, {"QX",2,3}, {"XY",3,4}, {"BR",5,6},
               {"RX",6,3}, {"YT",4,7}, {"YU",4,8}, {"UV",8,9}, {"VW",9,10},
               {"other-AP",0,1}, {"XQ",3,2}, {"YX",4,3}};
    ProtectedRoute a{"a","a/0/s0","plant",31,{0,1},{0},0};
    ProtectedRoute b{"b","b/0/s0","plant",31,{5},{},0};
    ProtectedRoute pa{"a","a/0/s0","plant",31,{0,1,2,3,4,8,9,10},{0,1,2,3,7,8,9},0};
    ProtectedRoute pb{"b","b/0/s0","plant",31,{5,6,3,4,7},{4,5,3,6},0};
    const std::array pair{PassageRoute{a,pa}, PassageRoute{b,pb}};

    SECTION("The approaches have room for both robots, even with a base already in motion") {
        const auto snapshot = linked_passages(g, pair);
        REQUIRE(snapshot);
        const auto& left = snapshot->at("a");
        const auto& right = snapshot->at("b");
        REQUIRE(left.sections.size() == 1);
        CHECK(left.sections.front().first == 3);
        CHECK(left.sections.front().last == 4);
        CHECK(left.sections.front().contacts.front().following);
        CHECK_FALSE(left.sections.front().contacts.front().opposing);
        CHECK(left.approach_edges == 1);  // A → P уже в base. Добавить можно только P → Q.
        CHECK(right.approach_edges == 1);
        const std::array robots{TrafficOccupant{"a","plant","A",false,true,0.5},
                                TrafficOccupant{"b","plant","B",true,true,0.5}};
        const auto l = std::span(pa.nodes).first(a.nodes.size() + left.approach_edges);
        const auto r = std::span(pb.nodes).first(b.nodes.size() + right.approach_edges);
        const DepartureGeometry geometry{g, robots};
        CHECK(geometry.clear_after("a", l, "b", r) == 0);
        // Узлы разные, но габариты могут не позволить такой подъезд.
        g.nodes[6].x = -2;
        g.nodes[6].y = -0.5;
        CHECK(geometry.clear_after("a", l, "b", r) != 0);
        CHECK(a.nodes == std::vector<std::uint32_t>{0,1});
        CHECK(b.nodes == std::vector<std::uint32_t>{5});
    }
    SECTION("A second crossing is distinct, a third one stays outside this comparison") {
        ProtectedRoute u{"u","u/0/s0","plant",31,{8},{},0};
        ProtectedRoute v{"v","v/0/s0","plant",31,{9},{},0};
        const std::array all{pair[0],pair[1],PassageRoute{u,u},PassageRoute{v,v}};
        const std::array reversed{all[3],all[2],all[1],all[0]};
        const auto snapshot = linked_passages(g, all);
        REQUIRE(snapshot);
        CHECK(snapshot == linked_passages(g, reversed));
        const auto& lane = snapshot->at("a").sections;
        REQUIRE(lane.size() == 2);
        CHECK(lane.at(1).first == 5);
        CHECK(lane.at(1).last == 5);
        CHECK(lane.at(1).contacts == std::vector<PassageContact>{{"u",5,0,false,true,false,false}});
        CHECK(snapshot->at("v").sections.size() == 1); // Его резерв остаётся видимым.
    }
    SECTION("Another visit to the same node is a separate occurrence") {
        pb.nodes = {5,6,3,2,3,4,7};
        pb.edges = {4,5,11,2,3,6};
        const auto snapshot = linked_passages(g, pair);
        REQUIRE(snapshot);
        const auto& contacts = snapshot->at("a").sections.at(0).contacts;
        CHECK(std::ranges::contains(contacts, PassageContact{"b",3,2,false,false,false,false}));
        CHECK(std::ranges::contains(contacts, PassageContact{"b",3,4,false,false,true,false}));
        CHECK(std::ranges::contains(contacts, PassageContact{"b",2,3,false,false,true,true}));
        const auto alone = linked_passages(g, std::span(pair).last(1));
        REQUIRE(alone);
        CHECK(alone->at("b").sections.empty());
    }
    SECTION("A future reverse lane is advice only and cannot shrink the current approach") {
        ProtectedRoute other{"c","c/0/s0","plant",31,{10},{},0};
        const std::array future{11U,11U};
        const std::array all{pair[0],pair[1],PassageRoute{other,other,future}};
        const auto snapshot = linked_passages(g, all);
        REQUIRE(snapshot);
        CHECK(snapshot->at("a").future == std::vector<FutureOpposition>{{"c",2}});
        CHECK(snapshot->at("a").approach_edges == 1);
        CHECK(snapshot->at("b").future.empty());
        const std::array premature{PassageRoute{a,pa,future},pair[1]};
        CHECK_FALSE(linked_passages(g, premature));
    }
    SECTION("Missing, mixed and stale inputs do not describe an empty road") {
        const std::array duplicate{pair[0],pair[0]};
        CHECK_FALSE(linked_passages(g, duplicate));
        SECTION("Different map") { pa.map = "elsewhere"; }
        SECTION("Different version") { ++b.version; ++pb.version; }
        SECTION("Different step") { pa.key = "a/0/s1"; }
        SECTION("Different robot") { pa.robot = "z"; }
        SECTION("Invalid progress") { pa.reached = a.reached = a.nodes.size(); }
        SECTION("Stale progress") { pa.reached = 1; }
        SECTION("Changed base edge") { pa.edges[0] = 10; }
        SECTION("Missing base") { b.nodes.clear(); }
        SECTION("Changed base node") { a.nodes.back() = 4; }
        SECTION("Wrong edge direction") { pa.edges[3] = 12; }
        SECTION("Out of range edge") { pb.edges[0] = 400; }
        SECTION("Invalid length") { pa.nodes.pop_back(); }
        SECTION("Prefix missing from plan") { pa.nodes = {0}; pa.edges.clear(); }
        CHECK_FALSE(linked_passages(g, pair));
    }
}

TEST_CASE("A shared crossing keeps all participants regardless of arrival order", "[linked-passages][group-passage]") {
    Graph graph{.map_id = "hub", .version = 3};
    graph.nodes.push_back({"junction"});
    std::vector<ProtectedRoute> bases, plans;
    for (std::uint32_t i = 0; i < 32; ++i) {
        const auto id = std::to_string(i);
        graph.nodes.push_back({id});
        graph.edges.push_back({id,i + 1,0});
        bases.push_back({id,id + "/0/s0","hub",3,{i+1},{},0});
        plans.push_back({id,id + "/0/s0","hub",3,{i+1,0},{i},0});
    }
    std::vector<PassageRoute> group, reversed;
    for (std::size_t i = 0; i < plans.size(); ++i) {
        group.push_back({bases[i],plans[i]});
        const auto j = plans.size() - i - 1;
        reversed.push_back({bases[j],plans[j]});
    }
    const auto snapshot = linked_passages(graph, group);
    REQUIRE(snapshot);
    REQUIRE(snapshot->size() == plans.size());
    CHECK(snapshot == linked_passages(graph, reversed));
    for (const auto& [robot, passages] : *snapshot) {
        REQUIRE(passages.sections.size() == 1);
        CHECK(passages.sections.front().contacts.size() == group.size() - 1);
        CHECK(passages.approach_edges == 0);
    }
}

TEST_CASE("A linked order compares the same exits and credits only independent travel",
          "[linked-order][group-passage]") {
    // A → P → X → Y → U и B → R → X → Y → V. Два независимых подхода к X.
    Graph g{.map_id = "north", .version = 7};
    g.nodes = {{"A",-10,0},{"P",-2,0},{"X",0,0},{"Y",2,0},{"U",4,0},
               {"B",0,-10},{"R",0,-2},{"V",2,2},{"Z",8,0},{"W",8,5}};
    g.edges = {{"AP",0,1,8},{"PX",1,2,2},{"XY",2,3,2},{"YU",3,4,2},
               {"BR",5,6,8},{"RX",6,2,2},{"YV",3,7,2},{"UZ",4,8,4},{"WZ",9,8,5},{"ZU",8,4,4}};
    for (std::size_t k = 0; k < g.nodes.size(); ++k) g.node_index.emplace(g.nodes[k].id, k);
    ProtectedRoute a{"a","a/0/s0","north",7,{0},{},0}, b{"b","b/0/s0","north",7,{5},{},0};
    ProtectedRoute pa{"a","a/0/s0","north",7,{0,1,2,3,4,8},{0,1,2,3,7},0};
    ProtectedRoute pb{"b","b/0/s0","north",7,{5,6,2,3,7},{4,5,2,6},0};
    std::map<std::string, ProtectedRoute> held{{"a",a},{"b",b}};
    std::vector<TrafficOccupant> fleet{{"a","north","A",false,true,0.5},
                                       {"b","north","B",false,true,0.5}};
    const std::array pair{PassageRoute{a,pa},PassageRoute{b,pb}};
    bool allow_approach = true;
    const auto compare = [&](std::span<const PassageRoute> routes) {
        GrantWindow window(g, 1.);
        routing::Router router(g, 1.);
        const auto initial = held;
        const auto robots = fleet;
        const RouteScene scene{g, router, window, fleet, held, {}, [&](const auto&, auto k, auto) {
            return allow_approach || k > 1;
        }};
        const auto result = compare_linked_orders(scene, routes);
        CHECK(held == initial);
        CHECK(fleet == robots);
        return result;
    };
    using Pick = LinkedChoice::Pick;
    SECTION("Two separate approaches save eight seconds without entering the merge") {
        const auto choice = compare(pair);
        REQUIRE(choice.selected == Pick::Approach);
        for (auto i : {0,1}) {
            REQUIRE(choice.options[i].cost);
            CHECK(choice.options[i].edges[i] == 4);
            CHECK(choice.options[i].edges[1-i] == 0);
            CHECK(choice.options[i].cost->finish == 31'000);
            CHECK(choice.options[i].cost->wait == 17'000);
        }
        const auto& together = choice.options[2];
        REQUIRE(together.cost);
        CHECK(together.edges == std::array<std::size_t,2>{1,1});
        CHECK(together.cost->finish == 23'000);
        CHECK(together.cost->wait == 9'000);
    }
    SECTION("A tie keeps the initial order, even after the input pair is reversed") {
        allow_approach = false;
        CHECK(compare(pair).selected == Pick::Original);
        CHECK(compare(std::array{pair[1],pair[0]}).selected == Pick::Original);
        g.edges[3].length += 1.;
        CHECK(compare(pair).selected == Pick::Original); // Ровно в пределах допуска.
        g.edges[3].length += 0.1;
        CHECK(compare(pair).selected == Pick::Reverse);
    }
    SECTION("A free route can go ahead of a blocked exit, without assigning an ETA to the blocker") {
        fleet.push_back({"park","north","U",true,false,0.5});
        const auto result = compare(pair);
        CHECK(result.selected == Pick::Reverse);
        CHECK(result.options[1].edges[1] == 4);
        CHECK_FALSE(result.options[0].cost);
        CHECK_FALSE(result.options[1].cost);
        CHECK_FALSE(result.options[2].cost);
        fleet.push_back({"other","north","V",true,false,0.5});
        CHECK(compare(pair).selected == Pick::Recheck);
    }
    SECTION("Distinct approach nodes do not make room for two bodies") {
        g.nodes[6].x = -2.;
        g.nodes[6].y = -0.5;
        const auto choice = compare(pair);
        CHECK_FALSE(choice.options[2].cost);
        CHECK(choice.options[2].edges == std::array<std::size_t,2>{0,0});
        CHECK(choice.selected != Pick::Approach);
    }
    SECTION("A second encounter with no reliable release time prevents a speculative swap") {
        allow_approach = false;
        g.edges[3].length += 4.;
        REQUIRE(compare(pair).selected == Pick::Reverse);
        ProtectedRoute c{"c","c/0/s0","north",7,{9},{},0};
        ProtectedRoute pc{"c","c/0/s0","north",7,{9,8},{8},0};
        fleet.push_back({"c","north","W",false,true,0.5});
        held.emplace("c",c);
        const auto result = compare(std::array{pair[0],pair[1],PassageRoute{c,pc}});
        CHECK(result.selected == Pick::Original);
        CHECK(result.downstream.contains("c"));
        CHECK(result.options[0].edges[0] == 4);
        CHECK(result.options[1].edges[1] == 4);
        const std::array future{9U};
        const auto advice = compare(std::array{pair[0],pair[1],PassageRoute{c,c,future}});
        CHECK(advice.selected == Pick::Original);
        CHECK(advice.downstream.contains("c"));
        CHECK(advice.options[0].edges[0] == 4);
    }
    SECTION("Mismatched snapshots and unconfirmed boundaries require a fresh decision") {
        SECTION("Different step") { held.at("a").key = "a/0/s1"; }
        SECTION("Incomplete plan inventory") { held.emplace("c",ProtectedRoute{"c","c/0/s0","north",7,{9},{},0}); }
        SECTION("No occupant") { fleet.pop_back(); }
        SECTION("Stale location") { fleet.front().node = "P"; }
        SECTION("Missing geometry") { fleet.front().radius.reset(); }
        SECTION("One driver already has a base") {
            a.nodes.push_back(1);
            a.edges.push_back(0);
            held.at("a") = a;
        }
        CHECK(compare(pair).selected == Pick::Recheck);
    }
}

TEST_CASE("A live merge applies a choice only to the same eligible pair and proposals",
          "[linked-live][group-passage]") {
    Graph graph{.map_id = "merge", .version = 1};
    graph.nodes = {{"A",-10,0},{"P",-2,0},{"X",0,0},{"Y",2,0},{"U",4,0},
                   {"B",0,-10},{"R",0,-2},{"V",2,2},{"Z",0,10}};
    graph.edges = {{"AP",0,1,8},{"PX",1,2,2},{"XY",2,3,2},{"YU",3,4,2},
                   {"BR",5,6,8},{"RX",6,2,2},{"YV",3,7,2},{"ZX",8,2,10}};
    for (std::size_t k = 0; k < graph.nodes.size(); ++k) graph.node_index.emplace(graph.nodes[k].id, k);
    ProtectedRoute a{"a","m1/0/s0","merge",1,{0},{},0}, b{"b","m2/0/s1","merge",1,{5},{},0};
    ProtectedRoute pa{"a",a.key,"merge",1,{0,1,2,3,4},{0,1,2,3},0};
    ProtectedRoute pb{"b",b.key,"merge",1,{5,6,2,3,7},{4,5,2,6},0};
    std::map<std::string, ProtectedRoute> held{{"a",a},{"b",b}};
    std::vector<TrafficOccupant> fleet{{"a","merge","A",false,true,0.5},
                                       {"b","merge","B",false,true,0.5}};
    const GrantWindow window(graph, 1.);
    routing::Router router(graph, 1.);
    std::vector<PassageRoute> routes{{b,pb},{a,pa}};
    std::vector<LinkedReady> ready{{"a",1,1},{"b",1,1}};
    bool approach = false;
    const auto choose = [&] {
        return linked_turns({graph,router,window,fleet,held,{},[&](const auto&, auto k, auto) {
            return approach || k > 1;
        }}, routes, ready);
    };
    SECTION("The ready queue breaks ties, not the order of the stored routes") {
        const auto turns = choose();
        REQUIRE(turns.size() == 2);
        CHECK(linked_preference(turns, pa, pb) == false);
        CHECK(linked_preference(turns, pb, pa) == true);
        std::ranges::reverse(ready);
        CHECK(linked_preference(choose(), pa, pb) == true);
    }
    SECTION("The final queue lets the only open exit go first and checks the next offer again") {
        fleet.push_back({"park","merge","U",true,false,0.5});
        const auto turns = choose();
        REQUIRE(turns.size() == 2);
        REQUIRE(turns.at("b").moves());
        CHECK_FALSE(turns.at("a").moves());
        const std::array offers{pa,pb};
        const std::array bids{junction_bid(window,"merge",{pa.nodes,pa.edges,0},{1,200},true),
                              junction_bid(window,"merge",{pb.nodes,pb.edges,0},{1,100},true)};
        REQUIRE(junction_order(bids).front() == 0);
        const auto order = junction_order(bids,[&](auto i, auto j) {
            return linked_preference(turns, offers[i], offers[j]).value_or(false);
        });
        REQUIRE(order == std::vector<std::size_t>{1,0});
        REQUIRE_FALSE(joint_base_issue(graph,router,fleet,held,std::span(&pb,1),{}));
        held.at("b") = pb;
        fleet.pop_back(); // Выезд U открыт, но общий участок уже выдан.
        CHECK(joint_base_issue(graph,router,fleet,held,std::span(&pa,1),{}));
        CHECK(choose().empty());
    }
    SECTION("Each approach stops before the merge and respects changes after the first grant") {
        approach = true;
        const auto turns = choose();
        REQUIRE(turns.size() == 2);
        const auto& left = turns.at("a");
        const auto& right = turns.at("b");
        REQUIRE(left.approach);
        REQUIRE(right.approach);
        CHECK_FALSE(linked_preference(turns,pa,pb).has_value());
        CHECK(left.limit.nodes == std::vector<std::uint32_t>{0,1});
        CHECK(right.limit.nodes == std::vector<std::uint32_t>{5,6});
        CHECK(linked_approach_after(turns,left.limit,right.limit));
        CHECK(linked_approach_after(turns,right.limit,left.limit));
        CHECK_FALSE(linked_approach_after(turns,pa,right.limit));
        CHECK_FALSE(linked_approach_after(turns,left.limit,b));
        CHECK_FALSE(linked_approach_after(turns,right.limit,right.limit));
        auto stale = left.limit;
        stale.key = "m1/0/s1";
        CHECK_FALSE(linked_approach_after(turns,stale,right.limit));
        REQUIRE_FALSE(joint_base_issue(graph,router,fleet,held,std::span(&left.limit,1),{}));
        held.at("a") = left.limit;
        CHECK_FALSE(joint_base_issue(graph,router,fleet,held,std::span(&right.limit,1),{}));
        fleet.push_back({"park","merge","R",true,false,0.5});
        CHECK(joint_base_issue(graph,router,fleet,held,std::span(&right.limit,1),{}));
        CHECK(held.at("b") == b);
    }
    SECTION("An outdated, different or shorter offer cannot take the estimated exit") {
        const auto turns = choose();
        REQUIRE(turns.at("a").fits(pa));
        SECTION("Different step") { pa.key = "m1/0/s1"; }
        SECTION("Different edit of the map") { ++pa.version; }
        SECTION("Different edge") { pa.edges.back() = 6; }
        SECTION("Advanced base") { ++pa.reached; }
        SECTION("Exit cut short") { pa.nodes.pop_back(); pa.edges.pop_back(); }
        SECTION("The peer stops before the merge") { pb.nodes.resize(2); pb.edges.resize(1); }
        CHECK_FALSE(linked_preference(turns,pa,pb).has_value());
    }
    SECTION("Priorities, waiting credit and third participants keep their own rules") {
        ProtectedRoute c{"c","m3/0/s0","merge",1,{8},{},0};
        ProtectedRoute pc{"c",c.key,"merge",1,{8,2,3,7},{7,2,6},0};
        SECTION("Aged rank") { ++ready[1].score; }
        SECTION("Different priority with identical effective rank") { ready[1].priority = 0; }
        SECTION("A state has not arrived yet") { ready.pop_back(); }
        SECTION("Duplicate state") { ready.push_back(ready.front()); }
        SECTION("Third route at the same entry") {
            held.emplace("c",c);
            fleet.push_back({"c","merge","Z",false,true,0.5});
            routes.push_back({c,pc});
        }
        CHECK(choose().empty());
    }
}

TEST_CASE("A terminal exit needs admission even when the road is free",
          "[opposing-order][group-passage]") {
    // Конечные P и Q лежат за полосой X–Y. Для остановки на них
    // требуется отдельный допуск. Свободных промежуточных выездов нет.
    Graph graph{.map_id = "lane"};
    graph.nodes = {{"A", -2, 0}, {"X", 0, 0}, {"Y", 3, 0}, {"P", 5, 0},
                   {"B", 3, 2}, {"Q", 0, 2}};
    graph.edges = {{"AX", 0, 1, 2}, {"XY", 1, 2, 3}, {"YP", 2, 3, 2},
                   {"BY", 4, 2, 2}, {"YX", 2, 1, 3}, {"XQ", 1, 5, 2}};
    const GrantWindow window(graph, 1.0);
    const std::array<TrafficOccupant, 2> fleet{{
        {"alpha","lane","A",true,true,0.2}, {"beta","lane","B",true,true,0.2}}};
    constexpr std::array a{0U, 1U, 2U, 3U}, b{4U, 2U, 1U, 5U};
    constexpr std::array ea{0U, 1U, 2U}, eb{3U, 4U, 5U};
    const GrantWindow::PassageEdges lane{0b10};
    std::array group{
        StoppedPassage{a, {1, 400}, lane, true, false, ea, 1, true, "alpha"},
        StoppedPassage{b, {1, 300}, lane, true, false, eb, 1, true, "beta"}};
    std::array<PassageTiming, 2> timing{{
        {2'000, 5'000, group[0].rank, false}, {2'000, 5'000, group[1].rank, false}}};
    std::vector<std::size_t> order{9};
    const auto pick = [&] {
        return plan_opposing_passage(window, timing, group, [](auto, auto) { return true; },
            {}, DepartureGeometry{graph, fleet}, {}, &order);
    };
    CHECK_FALSE(pick()); // Запасной выбор не обходит отказ обеих станций.
    CHECK(order.empty());
    timing[1].can_go_first = true;
    const auto single = pick();
    REQUIRE(single);
    CHECK(single->member == 1);
    CHECK(order.empty());
    timing[0].can_go_first = true;
    const auto both = pick();
    REQUIRE(both);
    CHECK(both->member == 0);
    CHECK(order == std::vector<std::size_t>{0, 1});
    // Другая задача старше по баллу. Сравнение времени не меняет приоритет.
    timing[1].rank.score = 2;
    const auto priority = pick();
    REQUIRE(priority);
    CHECK(priority->member == 1);
    CHECK(order.empty());
    // Граница обзора внутри маршрута не является конечной точкой.
    timing[0].can_go_first = timing[1].can_go_first = false;
    group[0].ends_step = false;
    const auto approach = pick();
    REQUIRE(approach);
    CHECK(approach->member == 0);
    CHECK(approach->edges == 3);
}
