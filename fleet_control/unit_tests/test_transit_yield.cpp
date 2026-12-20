#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "missions/WorkPoint.hpp"
#include "traffic/TransitYield.hpp"

#include <array>

namespace {

Graph warehouse() {
    Graph graph{.map_id = "warehouse", .version = 1};
    graph.nodes = {{"A", 0, 0}, {"B", 3, 0}, {"C", 6, 0}, {"G", 9, 0},
                   {"P", 3, 3}, {"Q", 6, 3}, {"D", 0, -9}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    const auto lane = [&](std::uint32_t from, std::uint32_t to, double meters) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, meters});
    };
    lane(0, 1, 3);
    lane(1, 2, 3);
    lane(2, 3, 3);
    lane(1, 4, 3);
    lane(4, 1, 3);
    lane(2, 5, 3);
    lane(5, 2, 3);
    lane(0, 6, 9);
    lane(6, 3, 14);
    return graph;
}

} // namespace

TEST_CASE("The transit start window belongs to one confirmed base revision", "[transit-yield-start][transit-yield]") {
    using namespace std::chrono_literals;
    using Clock = traffic::TransitStart::Clock;
    const Clock::time_point ack{};
    traffic::TransitStart start;
    CHECK_FALSE(start.deadline(1, ack));

    // После первого ACK даём секунду. Поздние копии этой и старой ревизии её не продлевают.
    start.confirm(1, ack);
    start.confirm(1, ack + 700ms);
    start.confirm(0, ack + 800ms);
    CHECK(start.deadline(1, ack + 999ms) == ack + 1s);
    CHECK_FALSE(start.deadline(1, ack + 1s));
    CHECK_FALSE(start.deadline(2, ack));

    // Получили движение или паузу. Та же base больше не считается запускающейся.
    start.finish();
    start.confirm(1, ack + 800ms);
    CHECK_FALSE(start.deadline(1, ack + 801ms));
}

TEST_CASE("A free edge into a junction is not a usable approach", "[transit-yield][yield-window]") {
    using namespace traffic;
    // A → B → C → G. Робот в C может уйти в Q. В B есть боковая ветка к P.
    auto graph = warehouse();
    const bool approach = GENERATE(false, true);
    CAPTURE(approach);
    if (approach) {
        // Без боковой ветки B становится точкой ожидания перед C.
        std::erase_if(graph.edges, [](const auto& e) { return e.from == 4 || e.to == 4; });
    }
    routing::Router router(graph, 1);
    const GrantWindow window(graph, 1);
    const std::array fleet{TrafficOccupant{"job", "warehouse", "A", true, true, 0.5},
                           TrafficOccupant{"idle", "warehouse", "C", true, false, 0.5}};
    const std::array held{ProtectedRoute{"job", "m", "warehouse", 1, {0}, {}, 0}};
    const ProtectedRoute path{"job", "m", "warehouse", 1, {0, 1, 2, 3}, {0, 1, 2}, 0};
    const auto yes = [](auto) { return true; };
    const auto gate = FixedRouteGate{}.plan_extension(graph, fleet, held, path, yes);
    REQUIRE(gate.granted);
    REQUIRE(gate.released_nodes == 2);
    REQUIRE(gate.blocking_robot == "idle");
    const auto issued = held.front().nodes.size();
    CHECK_FALSE(TransitYield::should_check(gate, issued));

    // Один и тот же свободный участок. Итог зависит от возможности остановки.
    const auto end = window.junction_end(held.front().nodes, path.nodes,
                                         gate.released_nodes - issued, true, yes);
    REQUIRE(end.has_value());
    REQUIRE(*end == (approach ? 1 : 0));
    REQUIRE(TransitYield::should_check(gate, issued, *end) == !approach);
    if (approach) return;

    const std::array<std::string, 1> idle{"idle"};
    const std::array<std::uint32_t, 1> goals{3};
    const auto move = plan_transit_yield(graph, router, window,
        {fleet, held, goals, {}}, path, idle, TransitYield::max_wait_seconds);
    REQUIRE(move);
    REQUIRE(move->moves.size() == 1);
    CHECK(move->moves.front().robot == "idle");
    CHECK(move->moves.front().route.nodes == std::vector<std::uint32_t>{2, 5});
    // Пока нет State об освобождении C, реальный проезд остаётся закрытым.
    CHECK_FALSE(FixedRouteGate{}.check(graph, fleet, held, path).granted);
    auto cleared = fleet;
    cleared[1].node = "Q";
    CHECK(FixedRouteGate{}.check(graph, cleared, held, path).granted);

    // Если Q нужна другой заявке, безопасного выезда нет.
    const std::array<std::uint32_t, 2> busy{3, 5};
    CHECK_FALSE(plan_transit_yield(graph, router, window,
        {fleet, held, busy, {}}, path, idle, TransitYield::max_wait_seconds));
}

TEST_CASE("A transit yield is checked at most once per decision", "[transit-yield][yield-window]") {
    using namespace traffic;
    // Уже выдано три узла. Проверяем продление, а не только первый старт.
    GateResult gate{.granted = true, .released_nodes = 4, .blocking_robot = "parked"};
    CHECK_FALSE(TransitYield::should_check(gate, 3));
    CHECK(TransitYield::should_check(gate, 3, 0));
    CHECK_FALSE(TransitYield::should_check(gate, 3, 1));

    SECTION("no physical blocker") { gate.blocking_robot.clear(); }
    SECTION("wait already selected") { gate.wait.emplace(); }
    SECTION("shorter free route") { gate.shorter_tail = true; }
    SECTION("detour or denial is evaluated before the window") {
        if (GENERATE(false, true)) gate.detour.emplace();
        else gate.granted = false;
        CHECK(TransitYield::should_check(gate, 3));
        CHECK_FALSE(TransitYield::should_check(gate, 3, 0));
        return;
    }
    CHECK_FALSE(TransitYield::should_check(gate, 3));
    CHECK_FALSE(TransitYield::should_check(gate, 3, 0));
}

TEST_CASE("A transit yield opens the whole short route before committing the first move", "[transit-yield]") {
    const auto graph = warehouse();
    routing::Router router(graph, 1);
    const traffic::GrantWindow window(graph, 1);
    const std::array occupants{
        traffic::TrafficOccupant{"moving", "warehouse", "A", true, true, 0.5},
        traffic::TrafficOccupant{"first", "warehouse", "B", true, false, 0.5},
        traffic::TrafficOccupant{"second", "warehouse", "C", true, false, 0.5},
    };
    const std::array held{traffic::ProtectedRoute{"moving", "job/0/s0", "warehouse", 1, {0}, {}, 0}};
    const traffic::ProtectedRoute wanted{"moving", "job/0/s0", "warehouse", 1, {0, 1, 2, 3}, {0, 1, 2}, 0};
    const std::array<std::string, 2> idle{"first", "second"};
    const std::array<std::uint32_t, 1> goals{3};
    const traffic::TransitSnapshot snapshot{occupants, held, goals, {}};

    // Уступка только одного робота оставит короткий путь закрытым.
    CHECK_FALSE(traffic::plan_transit_yield(graph, router, window, snapshot, wanted, std::span(idle).first(1), 14));
    const auto plan = traffic::plan_transit_yield(graph, router, window, snapshot, wanted, idle, 14);
    REQUIRE(plan);
    REQUIRE(plan->moves.size() == 2);
    CHECK(plan->moves[0].robot == "first");
    CHECK(plan->moves[0].route.nodes == std::vector<std::uint32_t>{1, 4});
    CHECK(plan->moves[1].robot == "second");
    CHECK(plan->moves[1].route.nodes == std::vector<std::uint32_t>{2, 5});
    CHECK(plan->seconds == 7);
    // Пока не пришёл State обоих роботов, живой допуск видит занятую дорогу.
    CHECK_FALSE(traffic::FixedRouteGate{}.check(graph, occupants, held, wanted).granted);

    // Уступка по времени проигрывает короткому объезду.
    CHECK_FALSE(traffic::plan_transit_yield(graph, router, window, snapshot, wanted, idle, 6));

    SECTION("A queued mission has first use of its workplace") {
        Mission queued;
        queued.map_id = graph.map_id;
        queued.steps.push_back({"Q"});
        const std::array active{&queued};
        const auto requested = work_point::remaining_arrival_nodes(graph, active, {});
        REQUIRE(requested == std::vector<std::uint32_t>{5});
        const traffic::TransitSnapshot taken{occupants, held, requested, {}};
        CHECK_FALSE(traffic::plan_transit_yield(graph, router, window, taken, wanted, idle, 14));
        CHECK_FALSE(traffic::transit_parking_path(graph, router, window, taken, "second", 2, 5));
    }

    SECTION("A newly issued route can revoke a proposed parking point") {
        const std::vector peers{
            occupants[0], occupants[1], occupants[2],
            traffic::TrafficOccupant{"peer", "warehouse", "Q", false, true, 0.5},
        };
        const std::array reserved{held.front(),
            traffic::ProtectedRoute{"peer", "other/0/s0", "warehouse", 1, {5, 2}, {6}, 0}};
        const traffic::TransitSnapshot occupied{peers, reserved, goals, {}};
        CHECK_FALSE(traffic::transit_parking_path(graph, router, window, occupied, "second", 2, 5));
    }

    SECTION("After State clears the first obstacle only one relocation is left") {
        auto moved = occupants;
        moved[1].node = "P";
        const traffic::TransitSnapshot new_state{moved, held, goals, {}};
        const auto remaining = traffic::plan_transit_yield(graph, router, window, new_state, wanted, idle, 14);
        REQUIRE(remaining);
        REQUIRE(remaining->moves.size() == 1);
        CHECK(remaining->moves.front().robot == "second");
        CHECK(remaining->moves.front().route.nodes == std::vector<std::uint32_t>{2, 5});
    }
}

TEST_CASE("A parked robot must leave the neighbor's unreleased passage clear", "[transit-yield]") {
    auto graph = warehouse();
    graph.nodes.push_back({"H", 1, 3.8});
    graph.nodes.push_back({"I", 5, 3.8});
    graph.node_index.emplace("H", 7);
    graph.node_index.emplace("I", 8);
    graph.edges.push_back({"side", 7, 8, 4});
    routing::Router router(graph, 1);
    const traffic::GrantWindow window(graph, 1);
    const std::array occupants{
        traffic::TrafficOccupant{"first", "warehouse", "B", true, false, 0.5},
        traffic::TrafficOccupant{"peer", "warehouse", "H", true, true, 0.5},
    };
    const std::array held{traffic::ProtectedRoute{"peer", "peer/0/s0", "warehouse", 1, {7}, {}, 0}};
    const std::array exits{traffic::ParkingContinuation{7, 8, false, "peer"}};
    // P достижима и не является вершиной пути H–I. Остановившийся в P
    // робот выступит корпусом на этот проезд, когда сосед получит продолжение.
    REQUIRE(traffic::transit_parking_path(graph, router, window, {occupants, held, {}, {}}, "first", 1, 4));
    CHECK_FALSE(traffic::transit_parking_path(graph, router, window, {occupants, held, {}, exits}, "first", 1, 4));
}

TEST_CASE("A confirmed transit departure can finish after the ordinary short wait",
          "[transit-yield-wait][transit-yield-arrival]") {
    using namespace std::chrono_literals;
    auto graph = warehouse();
    // Как в m-k8tnh8il: 30,31 с по прямой, 45,48 с по объезду,
    // уступающий робот проезжает поперёк прямого пути и останавливается в кармане.
    graph.edges = {{"AB", 0, 1, 7}, {"BG", 1, 3, 23.31},
                   {"AD", 0, 6, 21}, {"DG", 6, 3, 24.48},
                   {"PB", 4, 1, 4.005}, {"BQ", 1, 5, 3.657}};
    routing::Router router(graph, 1);
    const traffic::TimedDetourPlanner planner(graph, 1);
    std::array occupants{
        traffic::TrafficOccupant{"waiting", "warehouse", "A", true, true},
        traffic::TrafficOccupant{"yielding", "warehouse", "P", false, true},
    };
    std::array held{
        traffic::ProtectedRoute{"waiting", "job/0/s0", "warehouse", 1, {0}, {}, 0},
        traffic::ProtectedRoute{"yielding", "yield/0/s0", "warehouse", 1, {4, 1, 5}, {4, 5}, 0, true},
    };
    const traffic::ProtectedRoute wanted{"waiting", held[0].key, "warehouse", 1, {0, 1, 3}, {0, 1}, 0};
    using Clock = std::chrono::steady_clock;
    const Clock::time_point start{};
    const auto deadline = start + 30s;
    traffic::DetourObservation state{
        .moving_order = traffic::DetourOrder{1, 1},
        .confirmed_exit_edges = 2,
    };
    traffic::TransitClearance clearance{held[1].key, deadline};
    const auto plan = [&](Clock::time_point tick, const traffic::DetourWait* previous) {
        const traffic::DetourTiming timing{planner, [&](const auto&) { return state; }, tick, previous, {}, clearance};
        return traffic::FixedRouteGate{}.plan_extension(
            graph, occupants, held, wanted, [](auto) { return true; }, &router, &timing);
    };
    const auto first = plan(start + 404ms, nullptr);
    REQUIRE(first.wait);

    // Обычное ожидание уже истекло. State подтвердил B, выезд за B ещё выдан.
    held[1].reached = 1;
    occupants[1].node = "B";
    state.confirmed_exit_edges = 1;

    SECTION("State confirms movement past the ordinary waiting budget") {
        const auto still_leaving = plan(start + 10490ms, &*first.wait);
        REQUIRE(still_leaving.wait);
        CHECK_FALSE(still_leaving.granted);
        CHECK(still_leaving.wait->until == deadline);

        // Разрешение на прямой путь появляется после штатного прибытия в Q.
        held[1].reached = 2;
        occupants[1].node = "Q";
        const auto clear = plan(start + 12628ms, &*still_leaving.wait);
        CHECK(clear.granted);
        CHECK_FALSE(clear.detour);
        CHECK(clear.released_nodes == wanted.nodes.size());
    }

    SECTION("arrival at the authorized parking can follow a State with driving false") {
        state.moving_order.reset();
        clearance.awaiting_arrival = true;
        // Как на малом стенде, корпус уже у Q, но lastNodeId пока указывает B.
        const auto settling = plan(start + 12900ms, &*first.wait);
        REQUIRE(settling.wait);
        CHECK_FALSE(settling.granted);
        CHECK(settling.wait->until == deadline);
        CHECK_FALSE(traffic::FixedRouteGate{}.check(graph, occupants, held, wanted).granted);

        // State уже сообщил Q, отметка о завершении ещё идёт в потоке миссий.
        state.confirmed_exit_edges = 0;
        const auto pending_release = plan(start + 13000ms, &*settling.wait);
        REQUIRE(pending_release.wait);
        CHECK(pending_release.wait->until == deadline);

        // Продолжение разрешается после фактического освобождения резерва.
        held[1].reached = 2;
        occupants[1].node = "Q";
        const auto clear = plan(start + 13100ms, &*pending_release.wait);
        CHECK(clear.granted);
        CHECK_FALSE(clear.detour);
        CHECK(clear.released_nodes == wanted.nodes.size());
    }

    SECTION("a safe detour is used when the departure can no longer clear in time") {
        auto tick = start + 10490ms;
        SECTION("State says the yielding robot has stopped on B") {
            state.moving_order.reset();
            occupants[1].stationary = true;
        }
        SECTION("the remaining authorized base cannot clear B") {
            state.confirmed_exit_edges = 0;
        }
        SECTION("the hard deadline remains fixed even after progress") {
            tick = deadline;
        }
        SECTION("arrival at Q does not restart the common deadline") {
            tick = deadline;
            state.moving_order.reset();
            clearance.awaiting_arrival = true;
        }
        const auto detour = plan(tick, &*first.wait);
        REQUIRE(detour.granted);
        REQUIRE(detour.detour);
        CHECK_FALSE(detour.wait);
        CHECK(detour.detour->nodes == std::vector<std::uint32_t>{0, 6, 3});
        CHECK_FALSE(traffic::FixedRouteGate{}.check(graph, occupants, held, wanted).granted);
    }
}

TEST_CASE("A short work point exit must leave room for the queue", "[near-point-exit][transit-yield][projected-exit]") {
    using namespace traffic;
    enum Node : std::uint32_t { Point, Entry, Stop, East, Top, Corner, West, North };
    Graph g{.map_id = "yard", .version = 1};
    g.nodes = {{"P", 0, -4}, {"J", 0, 0}, {"S", 4, 0}, {"E", 8, 0},
               {"T", 0, 6}, {"C", 8, 6}, {"W", -6, 0}, {"N", 0, 10}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    const auto both = [&](auto from, auto to) {
        const auto i = static_cast<std::uint32_t>(g.edges.size());
        g.edges.push_back({std::to_string(i), from, to, 4});
        g.edges.push_back({std::to_string(i + 1), to, from, 4});
        return i;
    };
    // Два подхода W и N. После выезда P → J → S остаётся путь J ↔ T ↔ C ↔ E.
    const auto enter = both(Entry, Point);
    const auto side = both(Entry, Stop);
    both(Stop, East);
    const auto west = both(West, Entry);
    const auto north = both(North, Top);
    const auto down = both(Top, Entry);
    both(Top, Corner);
    both(Corner, East);
    std::vector<TrafficOccupant> fleet{{"first", "yard", "P", true, false, 0.6},
        {"w", "yard", "W", true, true, 0.6}, {"n", "yard", "N", true, true, 0.6}};
    std::vector<ProtectedRoute> held{{"w", "w/0/s0", "yard", 1, {West}, {}, 0},
                                     {"n", "n/0/s0", "yard", 1, {North}, {}, 0}};
    std::vector<ParkingContinuation> exits{{West, Point, true, "w"}, {North, Point, true, "n"}};
    std::vector<TransitPassage> passages{{"w", west}, {"w", enter}, {"n", north}, {"n", down}, {"n", enter}};
    std::vector<std::uint32_t> goals{Point, East, Corner};
    bool allowed = false;
    SECTION("both approaches remain usable") { allowed = true; }
    SECTION("the passage is the last way back") { g.edges.pop_back(); } // Нет E → C.
    SECTION("a later step needs the stop") { goals.push_back(Stop); }
    SECTION("an unconfirmed replacement still needs the lane") { passages.push_back({"w", side}); }
    SECTION("the entrance is reserved") {
        held[0].nodes.push_back(Entry);
        held[0].edges.push_back(west);
    }
    SECTION("the body would overlap the approach from W") { g.nodes[Stop].x = 0.8; }
    SECTION("the next robot has no route yet and its footprint needs the entrance") {
        passages.clear();
        exits.clear();
        // На схеме S не входит в J → P, но стоящий там робот перекроет въезд.
        g.nodes[Stop].x = 1.1;
        g.nodes[Stop].y = -2;
        fleet[1].radius = 0.3;
    }
    SECTION("a footprint is missing") { fleet[1].radius.reset(); }
    SECTION("a base belongs to a previous map") { held[1].version = 0; }
    routing::Router router(g, 1);
    const GrantWindow window(g, 1);
    const auto find = [&](std::optional<std::uint32_t> target = {}) {
        return near_point_departure(g, router, window, {fleet, held, goals, exits, passages},
                                    "first", Point, target);
    };
    const auto route = find();
    REQUIRE(route.has_value() == allowed);
    // У той же очереди проверяем стоянку S заранее и при фактическом выезде.
    // Северный робот остаётся защищённым, западный сохраняет свою base.
    const std::map<std::string, ProtectedRoute> bases{{"w", held[0]}, {"n", held[1]}};
    const work_point::DepartureTraffic traffic{fleet, bases, goals, exits};
    const work_point::NearbyExit exact{passages, Stop};
    const auto check_stop = [&](std::optional<ProjectedStop> waiting) {
        return work_point::departure_with_traffic(g, router, window, Point, "first", traffic, waiting, &exact);
    };
    CHECK(check_stop(ProjectedStop{"n", North}).has_value() == allowed);
    CHECK(check_stop({}).has_value() == allowed);
    CHECK_FALSE(check_stop(ProjectedStop{"n", Entry})); // Единственный въезд.
    CHECK_FALSE(check_stop(ProjectedStop{"n", Stop}));  // Сама стоянка занята.
    if (route) {
        CHECK(route->nodes == std::vector<std::uint32_t>{Point, Entry, Stop});
        CHECK(find(Stop));
        // Между расчётом и записью команды появилась чужая заявка на S.
        goals.push_back(Stop);
        CHECK_FALSE(find(Stop));
    }
}
