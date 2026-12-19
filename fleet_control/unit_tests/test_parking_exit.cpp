#include <catch2/catch_test_macros.hpp>

#include <array>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "missions/ExtensionCommand.hpp"
#include "traffic/FixedRouteGate.hpp"
#include "traffic/GrantWindow.hpp"
#include "traffic/JointBase.hpp"
#include "traffic/ParkingExit.hpp"

namespace {

constexpr std::uint32_t n003 = 0, n002 = 1, n001 = 2, n004 = 3, n033 = 4;
constexpr std::uint32_t side_start = 5, side_goal = 6;

Graph yard() {
    Graph graph;
    graph.nodes.resize(7);
    const auto road = [&](std::uint32_t from, std::uint32_t to) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, 1.0});
    };
    // У n003 два пути к n033. Стоянки n001 и n004 закрывают их по одному.
    road(n003, n002);
    road(n002, n001);
    road(n001, n033);
    road(n003, n004);
    road(n004, n033);
    road(side_start, side_goal);
    return graph;
}

} // namespace

TEST_CASE("Parking is delayed only when it removes the last available exit", "[parking-exit]") {
    const auto graph = yard();
    routing::Router router(graph, 1.0);
    const std::array steps{traffic::ParkingContinuation{n003, n033}};
    const std::array parked_at_n004{n004};

    // Первый шаг уже заканчивается в n003. Вторая стоянка перекроет продолжение.
    const auto blocked = traffic::parking_blocks_exit(router, n001, parked_at_n004, steps);
    REQUIRE(blocked);
    CHECK(*blocked == 0);

    // После подтверждённого освобождения n004 путь через него доступен.
    CHECK_FALSE(traffic::parking_blocks_exit(router, n001, {}, steps));
    CHECK_FALSE(traffic::parking_blocks_exit(router, side_goal, parked_at_n004, steps));
    CHECK_FALSE(traffic::parking_blocks_exit(router, n004, parked_at_n004, steps));

    const std::array both_parked{n001, n004};
    CHECK_FALSE(traffic::parking_blocks_exit(router, side_goal, both_parked, steps));
}

TEST_CASE("Parking exit checks use the direction and availability of each road", "[parking-exit]") {
    auto graph = yard();
    auto& alternate = graph.edges[3]; // n003 → n004
    REQUIRE(alternate.from == n003);
    REQUIRE(alternate.to == n004);

    SECTION("only the opposite direction is open") {
        std::swap(alternate.from, alternate.to);
    }
    SECTION("the alternate road is closed") {
        alternate.max_speed = 0.0;
    }

    routing::Router router(graph, 1.0);
    const std::array steps{traffic::ParkingContinuation{n003, n033}};
    CHECK(traffic::parking_blocks_exit(router, n001, {}, steps).has_value());
}

TEST_CASE("Parking exit identifies the affected continuation among other missions", "[parking-exit]") {
    routing::Router router(yard(), 1.0);
    const std::array parked{n004};
    const std::array steps{
        traffic::ParkingContinuation{side_start, side_goal}, // Независимое движение.
        traffic::ParkingContinuation{n033, n033},            // Робот уже на цели.
        traffic::ParkingContinuation{n003, n033}};
    const auto blocked = traffic::parking_blocks_exit(router, n001, parked, steps);
    REQUIRE(blocked);
    CHECK(*blocked == 2);

    // Стоянка может закрыть не только ребро пути, но и сам его старт или цель.
    CHECK(traffic::parking_blocks_exit(router, n003, parked, steps) == std::size_t{2});
    CHECK(traffic::parking_blocks_exit(router, side_goal, parked, steps) == std::size_t{0});
}

TEST_CASE("A new continuation can be checked against already reserved parking", "[parking-exit]") {
    routing::Router router(yard(), 1.0);
    const traffic::ParkingContinuation step{n003, n033};
    const std::array parked_at_n004{n004};
    const std::array parked_and_reserved{n004, n001};
    CHECK(traffic::parking_exit_available(router, step, parked_at_n004));
    CHECK_FALSE(traffic::parking_exit_available(router, step, parked_and_reserved));
}

TEST_CASE("A service pocket has the same single entrance and exit", "[shared-service-stop]") {
    Graph graph;
    graph.nodes.resize(3);
    graph.edges = {{"in", 1, 0, 1.0}, {"out", 0, 1, 1.0}, {"parallel-in", 1, 0, 1.0}};
    bool is_pocket = true;

    SECTION("parallel edges still have one neighbour") {}
    SECTION("a second entrance makes it a through node") {
        graph.edges.push_back({"other-in", 2, 0, 1.0});
        is_pocket = false;
    }
    SECTION("a second exit makes it a through node") {
        graph.edges.push_back({"other-out", 0, 2, 1.0});
        is_pocket = false;
    }
    SECTION("a one-way entrance cannot be used to leave") {
        graph.edges.erase(graph.edges.begin() + 1);
        is_pocket = false;
    }

    const traffic::GrantWindow window(graph, 1.0);
    if (is_pocket) {
        CHECK(window.single_access(0) == std::uint32_t{1});
    } else {
        CHECK_FALSE(window.single_access(0));
    }
}

TEST_CASE("A shared service visit requires its planned departure to clear the access",
          "[shared-service-stop]") {
    Graph graph;
    for (const auto* id : {"P", "J", "X", "Y"}) {
        graph.node_index.emplace(id, static_cast<std::uint32_t>(graph.nodes.size()));
        graph.nodes.push_back({id});
    }
    const std::array<std::string, 4> exit{"P", "J", "X", "Y"};
    const std::array blocked_access{std::uint32_t{1}};
    const std::array blocked_departure{std::uint32_t{2}};

    // P–J освобождает карман, а ожидание на J ещё перекрывает въезд.
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, std::span(exit).first(2), {}));
    CHECK(traffic::service_departure_clear(graph, 0, 1, exit, {}));
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, exit, blocked_access));
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, exit, blocked_departure));

    const std::array<std::string, 4> reentry{"P", "J", "X", "J"};
    CHECK_FALSE(traffic::service_departure_clear(graph, 0, 1, reentry, {}));
}

TEST_CASE("A shared visit can use a free departure around a blocked route", "[service-departure]") {
    using namespace traffic;
    enum Node : std::uint32_t { Pocket, Junction, Approach, Busy, Goal, Side, Body };
    enum Edge : std::uint32_t { Arrive, Enter, Leave, Direct, ToGoal, Back, Bypass, ToApproach };
    Graph graph{.map_id = "test", .version = 1};
    graph.nodes = {{"P", 0, -5}, {"J", 0, 0}, {"A", -6, 0}, {"X", 6, 0},
                   {"G", 0, 9}, {"S", -6, 4}, {"B", -3, 0.05}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"AJ", Approach, Junction, 6}, {"JP", Junction, Pocket, 5},
                   {"PJ", Pocket, Junction, 5}, {"JX", Junction, Busy, 6},
                   {"XG", Busy, Goal, 11}, {"JA", Junction, Approach, 6},
                   {"AG", Approach, Goal, 11}, {"SA", Side, Approach, 4}};
    std::vector<TrafficOccupant> fleet{{"visit", "test", "A", true, true, 0.3},
                                      {"park", "test", "X", true, false, 0.3}};
    std::map<std::string, ProtectedRoute> held{
        {"visit", {"visit", "visit/0/s0", "test", 1, {Approach, Junction, Pocket}, {Arrive, Enter}, 0}}
    };
    ProtectedRoute planned{"visit", "visit/0/s1", "test", 1,
                           {Pocket, Junction, Busy, Goal}, {Leave, Direct, ToGoal}, 0};
    std::optional<std::uint32_t> access = Junction;
    bool allow_detour = true;
    std::vector<std::uint32_t> expected{Pocket, Junction, Approach, Goal};

    SECTION("arrival releases the visitor's old approach") {
        // X занят. Когда visitor доедет до P, через A можно вернуться на свободную ветку.
    }
    SECTION("use the planned route when it is open") {
        fleet[1].node = "S";
        expected = planned.nodes;
    }
    SECTION("a through point can use another exit") {
        graph.edges.push_back({"PA", Pocket, Approach, 8});
        access.reset();
        expected = {Pocket, Approach, Goal};
    }
    SECTION("a reserved approach remains protected") {
        fleet[0].node = "J";
        held.at("visit").reached = 1;
        fleet.push_back({"peer", "test", "S", false, true, 0.3});
        held.emplace("peer", ProtectedRoute{"peer", "peer/0/s0", "test", 1,
                                            {Side, Approach}, {ToApproach}, 0});
        expected.clear();
    }
    SECTION("a body beside the bypass can close it") {
        fleet.push_back({"near", "test", "B", true, false, 0.3});
        expected.clear();
    }
    SECTION("the reverse road must be traversable") {
        graph.edges[Back].max_speed = 0.0;
        expected.clear();
    }
    SECTION("a step with a fixed route needs that route to be clear") {
        allow_detour = false;
        expected.clear();
    }
    SECTION("stopping at the entrance leaves the pocket obstructed") {
        planned.nodes = {Pocket, Junction};
        planned.edges = {Leave};
        expected.clear();
    }

    routing::Router router(graph, 1.0);
    const auto departure = service_departure_route(graph, router, planned, access, fleet, held, allow_detour);
    if (expected.empty()) {
        CHECK_FALSE(departure);
    } else {
        REQUIRE(departure);
        CHECK(departure->nodes == expected);
    }
}

TEST_CASE("A shared point departure preserves access for two waiting robots", "[shared-point-clearance][joint-grant]") {
    using namespace traffic;
    enum Node : std::uint32_t { Point, Access, Stop, Busy, Goal, West, North };
    enum Edge : std::uint32_t { Egress, Enter, Side, Onward, ToGoal, WestIn, NorthIn };
    Graph graph{.map_id = "queue", .version = 1};
    graph.nodes = {{"P", 0, -4}, {"J", 0, 0}, {"S", 4, 0}, {"B", 8, 0},
                   {"G", 12, 0}, {"W", -4, 0}, {"N", 0, 4}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"PJ", Point, Access, 4}, {"JP", Access, Point, 4},
                   {"JS", Access, Stop, 4}, {"SB", Stop, Busy, 4}, {"BG", Busy, Goal, 4},
                   {"WJ", West, Access, 4}, {"NJ", North, Access, 4}};
    const std::vector<TrafficOccupant> fleet{
        {"first", "queue", "P", true, true, 0.6}, {"late-west", "queue", "W", true, true, 0.6},
        {"late-north", "queue", "N", true, true, 0.6}, {"blocker", "queue", "B", true, true, 0.6}};
    std::map<std::string, ProtectedRoute> held;
    for (const auto& robot : fleet)
        held.emplace(robot.robot, ProtectedRoute{robot.robot, "test/0/s0", "queue", 1,
                                                {graph.node_index.at(robot.node)}, {}, 0});
    const ProtectedRoute planned{"first", "test/0/s1", "queue", 1,
                                 {Point, Access, Stop, Busy, Goal}, {Egress, Side, Onward, ToGoal}, 0};
    const std::array waiters{ParkingContinuation{West, Point, true, "late-west"},
                             ParkingContinuation{North, Point, true, "late-north"}};
    std::vector<std::uint32_t> parked;
    bool expect_exit = true;

    SECTION("both waiters retain a path to the common point") {}
    SECTION("the projected body reaches into the only entrance") {
        graph.nodes[Stop].x = 0.8;
        // Ребро J–S свободно, но корпус в S перекроет въезд из W и N.
        expect_exit = false;
    }
    SECTION("a permanent stop further ahead would trap the first robot") {
        parked.push_back(Busy);
        expect_exit = false;
    }
    SECTION("a proposed final parking spot must still leave a way out from S") {
        // Пока B временно занят, можно выехать в S. Если сосед закончит
        // миссию в G, то из S уже не доехать до цели.
        routing::Router router(graph, 1);
        const GrantWindow window(graph, 1);
        std::array exits{RequiredDeparture{"test/0/s0", planned, true,
            {window, parked, waiters, [](auto node) { return node == Stop; }}}};
        auto proposal = held.at("blocker");
        proposal.nodes.push_back(Goal);
        proposal.edges.push_back(ToGoal);
        std::vector<std::string> keys;
        auto through = proposal;
        CHECK(fit_joint_grant(graph, router, fleet, held, exits, through, {}, keys));
        proposal.terminal_parking = true;
        keys.clear();
        CHECK_FALSE(fit_joint_grant(graph, router, fleet, held, exits, proposal, {}, keys));
    }

    routing::Router router(graph, 1);
    const GrantWindow window(graph, 1);
    const ServiceDepartureLimits limits{window, parked, waiters, [](auto node) { return node == Stop; }};
    const auto departure = service_departure_route(graph, router, planned, Access, fleet, held, true, &limits);
    REQUIRE(departure.has_value() == expect_exit);
    if (departure) CHECK(departure->nodes == std::vector<std::uint32_t>{Point, Access, Stop});
}

TEST_CASE("Two independent extensions can close the last exit together", "[joint-base][joint-base-limit][joint-grant]") {
    using namespace traffic;
    enum Node : std::uint32_t { P, J, X, Y, G, A, B, T, U, V };
    Graph g{.map_id = "yard", .version = 3};
    g.nodes = {{"P",0,0},{"J",0,5},{"X",-5,5},{"Y",5,5},{"G",0,10},{"A",-5,0},{"B",5,0}};
    g.edges = {{"PJ",P,J,5},{"JP",J,P,5},{"JX",J,X,5},{"XG",X,G,7.1},
               {"JY",J,Y,5},{"YG",Y,G,7.1},{"AX",A,X,5},{"BY",B,Y,5},{"BX",B,X,11.2}};
    g.nodes.push_back({"T",7,2.5});
    g.edges.push_back({"BT",B,T,3.2});
    g.edges.push_back({"TY",T,Y,3.2});
    g.nodes.push_back({"U",15,0});
    g.nodes.push_back({"V",15,5});
    g.edges.push_back({"UV",U,V,5});
    routing::Router router(g, 1);
    GrantWindow window(g, 1);
    std::vector<TrafficOccupant> fleet{
        {"v","yard","P",true,true}, {"a","yard","A",true,true}, {"b","yard","B",true,true}};
    const std::map<std::string, ProtectedRoute> held{
        {"v", {"v","in","yard",3,{P},{}}}, {"a", {"a","a0","yard",3,{A},{}}},
        {"b", {"b","b0","yard",3,{B},{}}}};
    ProtectedRoute a{"a","a0","yard",3,{A,X},{6}};
    ProtectedRoute b{"b","b0","yard",3,{B,Y},{7}};
    std::array exits{RequiredDeparture{"in", {"v","out","yard",3,{P,J,X,G},{0,2,3}},
                                       true, {window, {}, {}, {}}}};
    const auto check = [&](auto proposals) {
        return joint_base_issue(g, router, fleet, held, proposals, exits);
    };

    // У каждого соседа есть свой проезд. Вместе они закрывают обе ветки.
    CHECK_FALSE(check(std::array{a}));
    CHECK_FALSE(check(std::array{b}));
    CHECK(check(std::array{a,b}) == JointBaseIssue{JointBaseIssue::NoExit, "v"});
    CHECK_FALSE(check(std::array{a})); // Отказ не изменил исходные резервы.

    // У a приоритет на X. Робот b может подъехать до T и оставить Y для v.
    const ProtectedRoute via{"b","b0","yard",3,{B,T,Y},{9,10}};
    const auto approach = longest_safe_base(g, router, fleet, held, std::array{a}, via, exits,
                                           [](auto) { return true; });
    REQUIRE(approach);
    CHECK(approach->nodes == std::vector<std::uint32_t>{B,T});
    CHECK_FALSE(check(std::array{a, *approach}));

    // Первый резерв уже установлен. Обычную выдачу можно сократить,
    // а для согласованного разъезда нужна вся предложенная длина.
    auto live = held;
    live.at("a") = a;
    auto trial = via;
    std::vector<std::string> keys;
    CHECK_FALSE(fit_joint_grant(g, router, fleet, live, exits, trial, {}, keys));
    CHECK(trial.nodes == via.nodes);
    REQUIRE(fit_joint_grant(g, router, fleet, live, exits, trial, [](auto) { return true; }, keys));
    REQUIRE(keys == std::vector<std::string>{"in"});
    CHECK(trial.nodes == approach->nodes);
    live.at("b") = trial;

    fms::v1::MoveProgress previous;
    previous.set_total_nodes(via.nodes.size());
    previous.set_released_nodes(1);
    fms::dispatch::v1::ExtendMissionRequest request;
    request.set_mission_id("approach");
    request.set_move_node_id("s0");
    request.set_revision(1);
    request.set_released_nodes(trial.nodes.size());
    ExtensionCommand command(request, previous);
    command.protected_arrivals = keys;
    const auto saved = command.request().SerializeAsString();
    CHECK(command.request().released_nodes() == 2);
    CHECK(joint_grant_clear(g, router, fleet, live, exits, command.protected_arrivals));

    // Пока БД писала команду, Y занял другой робот. Не меняем команду
    // и не снимаем резерв до повторной проверки на новом снимке.
    auto changed = fleet;
    changed.push_back({"c","yard","Y",true,true});
    live.emplace("c", ProtectedRoute{"c","c0","yard",3,{Y},{}});
    CHECK_FALSE(joint_grant_clear(g, router, changed, live, exits, command.protected_arrivals));
    CHECK(live.at("b").nodes == trial.nodes);
    live.erase("c");
    CHECK(joint_grant_clear(g, router, fleet, live, exits, keys));
    CHECK(command.request().SerializeAsString() == saved);
    CHECK_FALSE(joint_grant_clear(g, router, fleet, live, {}, keys));
    live.at("v").key = "next-step";
    CHECK(joint_grant_clear(g, router, fleet, live, {}, keys));

    // У другого выезда уже была проблема до выдачи. Не блокируем весь парк.
    auto closed = held;
    closed.at("a") = a;
    closed.at("b") = b;
    auto other_fleet = fleet;
    other_fleet.push_back({"d","yard","U",true,true});
    closed.emplace("d", ProtectedRoute{"d","d0","yard",3,{U},{}});
    ProtectedRoute independent{"d","d0","yard",3,{U,V},{11}};
    std::vector<std::string> unrelated;
    CHECK(fit_joint_grant(g, router, other_fleet, closed, exits, independent, {}, unrelated));
    CHECK(unrelated.empty());

    // Прямой конфликт двух base проверяем до поиска выезда.
    b.nodes.back() = X;
    b.edges.back() = 8;
    const auto conflict = check(std::array{a,b});
    REQUIRE(conflict);
    CHECK(conflict->kind == JointBaseIssue::Conflict);

    const JointBaseIssue invalid{JointBaseIssue::Invalid, "a"};
    CHECK(check(std::array{a,a}) == invalid);
    ++a.reached; // Предложение не может само подтвердить прибытие.
    CHECK(check(std::array{a}) == invalid);
    a.reached = 0;
    a.edges[0] = 7; // Ребро BY не соединяет A и X.
    CHECK(check(std::array{a}) == invalid);
    exits[0].arrival_key = "stale";
    CHECK(check(std::array<ProtectedRoute, 0>{}) == JointBaseIssue{JointBaseIssue::Invalid, "v"});
}

TEST_CASE("Choose the furthest safe stop without revoking a grant", "[joint-base][joint-base-limit]") {
    using namespace traffic;
    enum Node : std::uint32_t { A, B, C, D, E };
    Graph g{.map_id = "line", .version = 1};
    g.nodes = {{"A",0,0},{"B",2,0},{"C",4,0},{"D",6,0},{"E",8,0}};
    g.edges = {{"AB",A,B,2},{"BC",B,C,2},{"CD",C,D,2},{"DE",D,E,2}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    routing::Router router(g, 1);
    // Робот ещё у A. Проезд до B ему уже разрешён.
    std::vector<TrafficOccupant> fleet{{"r","line","A",false,true}, {"park","line","E",true,false}};
    const std::map<std::string, ProtectedRoute> held{{"r", {"r","step","line",1,{A,B},{0}}}};
    ProtectedRoute wanted{"r","step","line",1,{A,B,C,D,E},{0,1,2,3},0,true};
    const auto choose = [&](const std::function<bool(std::size_t)>& stop) {
        return longest_safe_base(g, router, fleet, held, {}, wanted, {}, stop);
    };
    const auto allow = [](auto) { return true; };

    // E занята. Из двух доступных остановок выбираем дальнюю.
    const auto far = choose(allow);
    REQUIRE(far);
    CHECK(far->nodes == std::vector<std::uint32_t>{A,B,C,D});
    CHECK(far->edges == std::vector<std::uint32_t>{0,1,2});
    CHECK_FALSE(far->terminal_parking);
    CHECK(far->reached == 0);

    // Через D можно ехать, но останавливаться там нельзя.
    const auto near = choose([&](auto i) { return wanted.nodes.at(i) != D; });
    REQUIRE(near);
    CHECK(near->nodes.back() == C);
    const auto wait = choose({});
    REQUIRE(wait);
    CHECK(wait->nodes == held.at("r").nodes);

    // На свободном пути сохраняем уже проверенную конечную точку.
    fleet.pop_back();
    const auto full = choose({});
    REQUIRE(full);
    CHECK(full->nodes == wanted.nodes);
    CHECK(full->terminal_parking);

    // Повреждённое последнее ребро нельзя отбросить и выдать часть пути.
    wanted.edges.back() = 0;
    CHECK_FALSE(choose(allow));
    wanted = held.at("r");
    wanted.terminal_parking = true; // Ожидание на границе не завершает миссию.
    CHECK_FALSE(choose(allow));
}

TEST_CASE("A recovery grant checks the actual base, not its horizon",
          "[joint-recovery][joint-grant]") {
    using namespace traffic;
    // Впереди ещё два ребра. У перекрёстка разрешён только подъезд до T.
    enum : std::uint32_t { B, T, Y, Z };
    ProtectedRoute grant{"b", "right/0/s0", "yard", 1, {B,T,Y,Z}, {0,1,2}};
    const auto window = [&] {
        grant.nodes.resize(2);
        grant.edges.resize(1);
        return true;
    };
    const auto fit = [&](auto& keys) {
        if (grant.nodes.back() != T) return false;
        keys.push_back("visit/0/s0");
        return true;
    };
    const auto keys = admit_joint_grant(GrantKind::Recovery, fit, window);
    REQUIRE(keys);
    CHECK(*keys == std::vector<std::string>{"visit/0/s0"});

    // Если допустимой границы нет, команду не создаём.
    CHECK_FALSE(admit_joint_grant(GrantKind::Recovery, fit, [] { return false; }));

    // Для обычного продления сохраняем прежний порядок проверок.
    grant.nodes = {B,T,Y,Z};
    grant.edges = {0,1,2};
    const auto stop = [&] { return grant.nodes.back() == T; };
    const auto shorten = [&](auto&) { return window(); };
    REQUIRE(admit_joint_grant(GrantKind::Extension, shorten, stop));
}

TEST_CASE("A visitor may leave by a different branch before the far lane clears",
          "[service-turn][service-departure]") {
    using namespace traffic;
    // P — общая точка, J — единственный въезд. В X стоит следующий робот.
    // На ветке J → S → B → G узел B пока занят третьим роботом.
    enum : std::uint32_t { P, J, X, S, B, G, T };
    Graph g{.map_id = "yard", .version = 1};
    g.nodes = {{"P",0,-4},{"J",0,0},{"X",-4,0},{"S",4,0},{"B",8,0},{"G",-4,4},{"T",0,4}};
    for (auto i = 0u; i < g.nodes.size(); ++i) g.node_index[g.nodes[i].id] = i;
    g.edges = {{"PJ",P,J,4},{"JP",J,P,4},{"JX",J,X,4},{"XJ",X,J,4},{"XG",X,G,4},
               {"JS",J,S,4},{"SJ",S,J,4},{"SB",S,B,4},{"BG",B,G,13},
               {"JT",J,T,4,3.0},{"TB",T,B,9,3.0}};
    std::vector<TrafficOccupant> fleet{{"first","yard","S",true,true,0.4},
        {"next","yard","X",true,true,0.4},{"far","yard","B",true,true,0.4}};
    std::map<std::string, ProtectedRoute> held{
        {"first", {"first","job/0/s0","yard",1,{S},{}}},
        {"next", {"next","peer/0/s0","yard",1,{X},{}}},
        {"far", {"far","far/0/s0","yard",1,{B},{}}}};
    const ProtectedRoute path{"first","job/0/s1","yard",1,{P,J,X,G},{0,2,4}};
    const std::array queue{ParkingContinuation{X,P,true,"next"}};
    std::vector<std::uint32_t> parked;
    bool available = true, movable = true, expect = false;
    SECTION("only the two clear edges can be released") { expect = true; }
    SECTION("another request already needs the stop") { available = false; }
    SECTION("a fixed step cannot change its route") { movable = false; }
    SECTION("terminal parking cuts off the only onward route") { parked.push_back(B); }
    SECTION("the branch is closed in the outgoing direction") { g.edges.erase(g.edges.begin() + 5); }
    SECTION("the only way onward would return through the entrance") { g.edges.erase(g.edges.begin() + 7); }
    SECTION("the body at the stop would block the next arrival") { g.nodes[S].x = 0.6; }

    routing::Router router(g, 1);
    const GrantWindow window(g, 1);
    bool other = false;
    const ServiceDepartureLimits limits{window, parked, queue, [&](auto n) {
        return (available && n == S) || (other && n == T);
    }};
    const auto exit = service_departure_route(g, router, path, J, fleet, held, movable, &limits);
    REQUIRE(exit.has_value() == expect);
    if (!exit) return;
    CHECK(exit->nodes == std::vector<std::uint32_t>{P,J,S});
    CHECK(held.at("first").nodes == std::vector<std::uint32_t>{S});

    // Новое подтверждение старта обязательно. Старый подъезд менять нельзя.
    const ServiceTurn turn{path.key, exit->edges[1]};
    auto recheck = [&] {
        std::vector<ProtectedRoute> bases;
        for (const auto& [id, base] : held) bases.push_back(base);
        return service_turn(g, router, path, fleet, bases, limits, &turn);
    };
    CHECK_FALSE(recheck());
    fleet[0].node = "P";
    held.at("first") = {"first", path.key, "yard", 1, {P}, {}};
    const auto checked = recheck();
    REQUIRE(checked);
    CHECK(checked->released_edges == 2);
    CHECK(checked->route.nodes == std::vector<std::uint32_t>{P,J,S,B,G});

    // Открылся более быстрый путь через T. Сохраняем согласованный S,
    // пока он доступен. С новой помехой ищем другой безопасный выезд.
    other = true;
    const auto kept = recheck();
    REQUIRE(kept);
    CHECK(kept->route.nodes[2] == S);
    available = false;
    const auto changed = recheck();
    REQUIRE(changed);
    CHECK(changed->route.nodes[2] == T);
    CHECK(changed->route.seconds < kept->route.seconds);
    other = false;
    available = true;

    // Пока робот ехал в P, другой робот мог занять S или получить туда base.
    fleet.push_back({"late","yard","S",true,false,0.4});
    CHECK_FALSE(recheck());
    fleet.pop_back();
    available = false;
    CHECK_FALSE(recheck());
    available = true;
    held.at("first").nodes.push_back(J);
    held.at("first").edges.push_back(0);
    CHECK_FALSE(recheck());
}
