#include "assignment/StartForecast.hpp"
#include "missions/FinishingMove.hpp"
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "assignment/ReadyMissionPair.hpp"
#include "assignment/ReadyMissionSelection.hpp"
#include "traffic/AssignmentTraffic.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {

Mission job(std::string id, std::string pickup, std::int64_t created_at) {
    return Mission{.id = std::move(id), .map_id = "warehouse",
                   .steps = {{std::move(pickup)}}, .created_at_ms = created_at};
}

struct Estimate {
    std::optional<double> seconds;
    bool clear = true;
};

struct PairEstimate {
    std::size_t robot_index;
    std::optional<double> seconds;
    bool clear = true;
};

}  // namespace

TEST_CASE("Ready missions prefer a short approach with a known ETA", "[ready-missions]") {
    Graph graph;
    graph.map_id = "warehouse";
    graph.version = 1;
    graph.nodes = {{"S"}, {"X"}, {"P"}, {"Q"}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i) graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"SX", 0, 1, 1}, {"XP", 1, 2, 1}, {"SQ", 0, 3, 7}};
    std::vector<traffic::TrafficOccupant> occupants{{"A", "warehouse", "S", true, false}};
    auto old = job("old", "P", 1'000);
    auto newer = job("new", "Q", 1'010);
    std::size_t expected = 0;
    std::optional<double> seconds;
    assignment::ReadyTurns turns;
    bool counts = false;

    SECTION("a pickup where the robot just finished wins") {
        // Как в случае №11 на n067, до новой погрузки ехать 0 м.
        newer.steps.front().node_id = "S";
        expected = 1;
        seconds = 0.0;
        counts = true;
    }
    SECTION("an occupied exit makes the free branch preferable") {
        occupants.push_back({"B", "warehouse", "X", true, false});
        expected = 1;
        seconds = 7.0;
    }
    SECTION("a protected job with a clear path goes before the local pickup") {
        newer.steps.front().node_id = "S";
        turns.overtaken(old);
        seconds = 2.0;
    }
    SECTION("when the exit is free the original short route wins") {
        seconds = 2.0;
    }
    SECTION("two unknown waits preserve the original choice") {
        occupants.push_back({"B", "warehouse", "X", true, false});
        occupants.push_back({"C", "warehouse", "Q", true, false});
    }

    routing::Router router(graph, 1.0);
    const traffic::AssignmentTraffic snapshot(graph, occupants, {});
    std::array queue{&old, &newer};
    const auto [selected, result, counted] = assignment::select_ready_mission(queue, turns,
        [&](const Mission& mission, double, bool clear_only) {
            const auto target = graph.find_node(mission.steps.front().node_id);
            REQUIRE(target);
            return snapshot.assess(router, "A", 0, graph.arrival_nodes(*target), clear_only);
        });
    REQUIRE(result);
    CHECK(selected == expected);
    CHECK(result->seconds == seconds);
    CHECK(counted == counts);
    CHECK(old.state == "QUEUED");
    CHECK(newer.state == "QUEUED");
}

TEST_CASE("Ready mission selection preserves priority and seniority", "[ready-missions]") {
    auto old = job("old", "P", 1'000);
    auto newer = job("new", "Q", 1'010);
    auto last = job("last", "S", 1'011);
    std::array queue{&old, &newer, &last};
    double alternative_eta = 0.0;
    std::size_t expected = 0;

    SECTION("a nearby automatic job from the same batch can go first") { expected = 1; }
    SECTION("a newer batch cannot overtake the old one") {
        newer.created_at_ms = old.created_at_ms + assignment::kReadyMissionAgeGapMs + 1;
        last.created_at_ms = newer.created_at_ms + 1;
    }
    SECTION("higher priority goes first") { old.priority = 2; }
    SECTION("an explicitly requested robot keeps the order of its mission") { newer.requested_robot_id = "A"; }
    SECTION("a head with a requested robot is evaluated on its own") { old.requested_robot_id = "A"; }
    SECTION("equal arrival times keep FIFO") { alternative_eta = 20.0; }

    const auto [selected, result, counted] = assignment::select_ready_mission(queue, {},
        [&](const Mission& mission, double, bool) -> std::optional<Estimate> {
            return Estimate{&mission == &old ? 20.0 : alternative_eta};
        });
    REQUIRE(result);
    CHECK(selected == expected);
    CHECK(counted == (expected != 0));
}

TEST_CASE("Ready mission selection bounds route search in a large queue", "[ready-missions]") {
    std::array<Mission, assignment::kReadyMissionWindow + 1> jobs;
    std::array<Mission*, assignment::kReadyMissionWindow + 1> queue{};
    for (std::size_t i = 0; i < jobs.size(); ++i) queue[i] = &jobs[i];

    std::vector<double> limits;
    const auto [selected, result, counted] = assignment::select_ready_mission(queue, {},
        [&](const Mission& mission, double limit, bool) -> std::optional<Estimate> {
            limits.push_back(limit);
            if (&mission == &jobs[1]) return std::nullopt; // Маршрута к этой цели пока нет.
            return Estimate{&mission == &jobs.back() ? 0.0 : 20.0};
        });
    REQUIRE(result);
    CHECK(selected == 0);
    CHECK_FALSE(counted);
    REQUIRE(limits.size() == assignment::kReadyMissionWindow);
    CHECK(limits[1] == 20.0);
}

TEST_CASE("Only an overtake with an open approach earns the next turn", "[ready-missions][ready-mission-seniority]") {
    auto old = job("old", "P", 1'000);
    auto newer = job("new", "S", 1'010);
    std::array queue{&old, &newer};
    bool exit_open = false;
    const auto evaluate = [&](const Mission& mission, double, bool clear_only) -> std::optional<Estimate> {
        if (&mission != &old) return Estimate{0.0, true};
        // Быстрый путь старшей занимает 6 с с учётом прогноза. Свободный
        // объезд занимает 12 с и появляется только после освобождения выезда.
        if (!clear_only) return Estimate{6.0, false};
        if (exit_open) return Estimate{12.0, true};
        return std::nullopt;
    };

    assignment::ReadyTurns turns;
    const auto blocked = assignment::select_ready_mission(queue, turns, evaluate);
    CHECK(blocked.offset == 1);
    CHECK_FALSE(blocked.counted_overtake);

    exit_open = true;
    const auto first = assignment::select_ready_mission(queue, turns, evaluate);
    CHECK(first.offset == 1);
    REQUIRE(first.counted_overtake);
    turns.overtaken(old);

    exit_open = false;
    const auto blocked_again = assignment::select_ready_mission(queue, turns, evaluate);
    CHECK(blocked_again.offset == 1);
    CHECK_FALSE(blocked_again.counted_overtake);

    // У старшей остаётся приоритет, пока она ждёт освобождения пути.
    exit_open = true;
    const auto released = assignment::select_ready_mission(queue, turns, evaluate);
    REQUIRE(released.candidate);
    CHECK(released.offset == 0);
    CHECK(released.candidate->clear);
    CHECK(released.candidate->seconds == 12.0);
    CHECK_FALSE(released.counted_overtake);
}

TEST_CASE("Close robot releases share a fixed assignment deadline", "[ready-mission-pair]") {
    using namespace std::chrono_literals;
    const assignment::ReadyPairClock::time_point first{};
    const auto deadline = assignment::ready_pair_deadline(first, first, true);
    REQUIRE(deadline);
    CHECK(*deadline == first + 500ms);
    // Интервал между возможностями назначения из заезда v10.
    CHECK(assignment::ready_pair_deadline(first, first + 408ms, true) == deadline);
    CHECK_FALSE(assignment::ready_pair_deadline(first, first + 500ms, true));
    CHECK_FALSE(assignment::ready_pair_deadline(first, first, false));
}

TEST_CASE("Two idle robots take the oldest job and a local pickup together", "[ready-mission-pair]") {
    auto old = job("8", "n065", 1'000);
    auto intermediate = job("10", "n059", 1'010);
    auto local_a = job("11", "n067", 1'011);
    auto local_b = job("12", "n061", 1'012);
    std::array queue{&old, &intermediate, &local_a, &local_b};
    // Свободные подходы из кадра v10 для AMR 03 и AMR 06. Пустая
    // оценка означает, что весь путь к погрузке сейчас занят.
    const std::array<std::array<std::optional<double>, 4>, 2> approaches{{
        {33.223, std::nullopt, 0.0, std::nullopt},
        {52.913, std::nullopt, std::nullopt, 0.0},
    }};
    const auto evaluate = [&](const Mission& mission, std::size_t robot, double limit)
        -> std::optional<PairEstimate> {
        const auto offset = static_cast<std::size_t>(std::find(queue.begin(), queue.end(), &mission) - queue.begin());
        const auto seconds = approaches[robot][offset];
        if (!seconds || *seconds >= limit) return std::nullopt;
        return PairEstimate{robot, seconds};
    };
    assignment::ReadyTurns turns;
    turns.overtaken(old);
    const auto cohort = assignment::ready_pair_cohort(queue);
    const auto pair = assignment::select_ready_pair(cohort, {0, 1}, evaluate, turns);
    REQUIRE(pair);
    CHECK(pair->first.robot_index == 0);
    CHECK(pair->second_robot == 1);
    REQUIRE(pair->second_offset == 3);
    CHECK(cohort[pair->second_offset]->id == "12");
    CHECK(old.state == "QUEUED");

    const auto rechecked = assignment::select_ready_partner(cohort.subspan(1), 1, evaluate, turns);
    REQUIRE(rechecked);
    CHECK(rechecked->offset == 2);
    CHECK_FALSE(rechecked->overtaken); // У №10 и №11 сейчас нет свободного подхода.

    const auto blocked_after_first = assignment::select_ready_partner(cohort.subspan(1), 1,
        [&](const Mission& mission, std::size_t robot, double limit) -> std::optional<PairEstimate> {
            if (&mission == &local_b) return std::nullopt;
            return evaluate(mission, robot, limit);
        }, turns);
    CHECK_FALSE(blocked_after_first);
}

TEST_CASE("A protected ready job keeps the second place in a pair", "[ready-mission-pair]") {
    auto first = job("first", "P", 1'000);
    auto older = job("older", "Q", 1'010);
    auto local = job("local", "R", 1'011);
    std::array queue{&first, &older, &local};
    bool older_clear = true;
    bool local_clear = true;
    std::size_t expected = 1;

    SECTION("a free protected approach keeps priority") {}
    SECTION("a blocked protected approach leaves room for the local job") {
        older_clear = false;
        expected = 2;
    }
    SECTION("no second clear approach leaves assignment to the ordinary loop") {
        older_clear = local_clear = false;
        expected = 0;
    }

    assignment::ReadyTurns turns;
    turns.overtaken(older);
    const auto pair = assignment::select_ready_pair(assignment::ready_pair_cohort(queue), {0, 1},
        [&](const Mission& mission, std::size_t robot, double limit) -> std::optional<PairEstimate> {
            if ((robot == 0) != (&mission == &first)) return std::nullopt;
            const double seconds = &mission == &local ? 0.0 : 10.0;
            if (seconds >= limit) return std::nullopt;
            // Даже известное ожидание здесь не считается свободным подъездом.
            const bool clear = &mission == &first || (&mission == &older ? older_clear : local_clear);
            return PairEstimate{robot, seconds, clear};
        }, turns);
    if (expected == 0) {
        CHECK_FALSE(pair);
    } else {
        REQUIRE(pair);
        CHECK(pair->second_offset == expected);
    }
}

TEST_CASE("Joint assignment keeps the bounds of the ready queue", "[ready-mission-pair]") {
    std::array<Mission, assignment::kReadyMissionWindow + 1> jobs;
    std::array<Mission*, assignment::kReadyMissionWindow + 1> queue{};
    for (std::size_t i = 0; i < jobs.size(); ++i) {
        jobs[i] = job("job" + std::to_string(i), "P", 1'000);
        queue[i] = &jobs[i];
    }
    std::size_t expected = assignment::kReadyMissionWindow;
    SECTION("the search uses the existing queue limit") {}
    SECTION("a priority change ends the cohort") {
        jobs[0].priority = 2;
        expected = 1;
    }
    SECTION("a different map ends the cohort") {
        jobs[1].map_id = "other";
        expected = 1;
    }
    SECTION("a requested robot keeps its place") {
        jobs[1].requested_robot_id = "A";
        expected = 1;
    }
    SECTION("a later batch keeps its place") {
        jobs[1].created_at_ms += assignment::kReadyMissionAgeGapMs + 1;
        expected = 1;
    }
    CHECK(assignment::ready_pair_cohort(queue).size() == expected);
}

TEST_CASE("A protected job permits one local start only with a real gain", "[ready-allocation]") {
    using namespace assignment;
    // 0 на старте младшей. У 1 осталось последнее ребро, его цена уже в ETA.
    std::array<Costs, 2> rows{};
    rows[0][0] = ApproachCost{24, 24};
    rows[0][1] = ApproachCost{0, 0, true};
    rows[1][0] = ApproachCost{38, 35};
    rows[1][1] = ApproachCost{18, 18};
    const auto pick = [&](Turn t) { return local_gain(rows, 2, t, 1); };

    SECTION("only the first protected turn may be deferred") {
        CHECK_FALSE(pick(Turn::Normal));
        const auto plan = pick(Turn::Protected);
        REQUIRE(plan);
        CHECK(plan->robot[0] == 1);
        CHECK(plan->robot[1] == 0);
        CHECK_FALSE(pick(Turn::Next));
        return;
    }
    SECTION("no clear approach for the peer") { rows[1][0].reset(); }
    SECTION("local exit closed") { rows[0][1].reset(); }
    SECTION("a short drive is not a local start") { rows[0][1] = ApproachCost{0.1, 0.1}; }
    SECTION("the last edge consumes the entire gain") { rows[1][0]->seconds = 42; }
    SECTION("no saving in metres") { rows[1][0]->metres = 42; }
    SECTION("the baseline already has a local start") { rows[1][1] = ApproachCost{0, 0, true}; }
    SECTION("a missing reference route cannot prove a saving") { rows[1][1].reset(); }
    SECTION("unknown ETA") { rows[1][0]->seconds = std::numeric_limits<double>::infinity(); }
    SECTION("two confirmed idle robots can start together") {
        REQUIRE(local_gain(rows, 2, Turn::Normal, 2));
        return;
    }
    CHECK_FALSE(pick(Turn::Protected));
}

TEST_CASE("Group cost accounts for the next job without reusing a robot", "[ready-allocation]") {
    using namespace assignment;
    std::array<Costs, 3> rows{};
    rows[0][0] = ApproachCost{24, 24};
    rows[0][1] = ApproachCost{0, 0, true};
    rows[1][0] = ApproachCost{38, 35};
    rows[1][1] = ApproachCost{18, 18};
    rows[1][2] = ApproachCost{0, 0, true};
    rows[2][1] = ApproachCost{20, 20};
    rows[2][2] = ApproachCost{40, 40};
    // Выбор только по первой паре заставил бы третьего ехать 40 м вместо нуля.
    REQUIRE(local_gain(std::span(rows).first(2), 2, Turn::Protected, 1));
    CHECK_FALSE(local_gain(rows, 3, Turn::Protected, 1));
    rows[2][2] = ApproachCost{1, 1};
    rows[1][2] = ApproachCost{8, 8};
    const auto plan = local_gain(rows, 3, Turn::Protected, 1);
    REQUIRE(plan);
    CHECK(plan->robot[2] == 2);
    CHECK_FALSE(allocate(rows, 4));
    std::array<Costs, kReadyMissionWindow + 1> many{};
    for (auto& row : many) row.fill(ApproachCost{1, 1});
    CHECK_FALSE(allocate(many, kReadyMissionWindow + 1));
    const auto full = allocate(many, kReadyMissionWindow);
    REQUIRE(full);
    for (std::size_t n = 0; n < kReadyMissionWindow; ++n) CHECK(full->robot[n] == n);
}

TEST_CASE("Only independent automatic moves take part in the comparison", "[ready-allocation]") {
    auto m = job("local", "P", 5);
    m.steps.push_back({"Q"});
    REQUIRE(assignment::comparable_move(m));
    SECTION("manual") { m.requested_robot_id = "R"; }
    SECTION("yield") { m.yield_from = "P"; }
    SECTION("action") { m.steps.back().actions.push_back({{"actionType", "pick"}}); }
    SECTION("dependency") { m.steps.front().after_drop_mission_id = "source"; }
    SECTION("already assigned") { m.state = "ASSIGNED"; }
    CHECK_FALSE(assignment::comparable_move(m));
}

TEST_CASE("Forecast a finishing robot only on a confirmed path to the goal", "[finishing-move]") {
    namespace v = fms::v1;
    Graph g;
    g.map_id = "warehouse";
    g.version = 2;
    g.nodes = {{"A"}, {"X"}, {"B"}, {"C"}};
    g.node_index = {{"A", 0}, {"X", 1}, {"B", 2}, {"C", 3}};
    g.edges = {{"AX", 0, 1, 7}, {"XB", 1, 2, 2}, {"BC", 2, 3, 3}};
    const routing::Router router(g, 1.0);
    auto m = job("trip", "A", 10);
    m.steps.push_back({"C"});
    m.state = "RUNNING";
    m.current_step = 1;
    m.robot_id = "R";
    const auto reached = GENERATE(0u, 1u, 2u);
    CAPTURE(reached);
    traffic::ProtectedRoute base{"R", "trip/0/s1", g.map_id, g.version, {0, 1, 2, 3}, {0, 1, 2}, reached, true};
    v::MoveProgress p;
    p.set_last_node_id(g.nodes[reached].id);
    p.set_last_node_index(reached);
    p.set_total_nodes(4);
    p.set_released_nodes(4);
    p.set_revision(2);
    p.set_confirmed_revision(2);
    v::RobotStatus s;
    s.set_connection(v::CONNECTION_STATE_ONLINE);
    s.set_operating_mode(v::OPERATING_MODE_AUTOMATIC);
    s.mutable_safety()->set_emergency_stop(v::EMERGENCY_STOP_NONE);
    s.set_robot_id("R");
    s.set_mission_id("trip");
    s.set_localized(true);
    s.set_driving(true);
    s.mutable_pose()->set_map_id(g.map_id);
    s.set_last_node_id(p.last_node_id());
    auto* order = s.mutable_observed_order();
    order->set_order_id("trip-s1");
    order->set_update_id(2);
    order->set_node_sequence(2 * reached);
    std::int64_t age = 400;
    const auto valid = [&] { return assignment::finishing_move(m, g, base, p, s, age); };
    REQUIRE(valid());
    // После нового State пройденные рёбра больше не участвуют в оценке.
    constexpr std::array seconds{12.0, 5.0, 3.0};
    CHECK(assignment::remaining_seconds(base, router) == seconds[reached]);
    SECTION("stopped by obstacle") { s.set_driving(false); }
    SECTION("paused") { s.set_paused(true); }
    SECTION("robot error") { s.add_errors(); }
    SECTION("safety field") { s.mutable_safety()->set_field_violation(true); }
    SECTION("different attempt") { order->set_order_id("trip-s1-a2"); }
    SECTION("new revision has not been accepted") { p.set_revision(3); }
    SECTION("a horizon remains") { p.set_released_nodes(3); }
    SECTION("the node is not confirmed") { order->set_node_sequence(2 * reached + 2); }
    SECTION("waiting for a grant") { p.set_waiting_for_release(true); }
    SECTION("update rejected") { p.set_update_rejected("rejected"); }
    SECTION("another map version") { ++base.version; }
    SECTION("missing edge") { base.edges.pop_back(); }
    SECTION("unknown edge") { base.edges[reached] = 99; }
    SECTION("disconnected path") { base.edges[reached] = (reached + 1) % 3; }
    SECTION("unknown node") { base.nodes[reached + 1] = 99; }
    SECTION("no remaining edge") { base.reached = base.edges.size(); }
    SECTION("wrong last edge") { base.edges.back() = 0; }
    SECTION("the reserved end is not the final goal") { m.steps.back().node_id = "A"; }
    SECTION("not the last step") { m.steps.push_back({"A"}); }
    SECTION("there is an action at the finish") { m.steps.back().actions.push_back("drop"); }
    SECTION("stale state") { age = traffic::DetourTiming::state_interval + 1; }
    SECTION("future state") { age = -1; }
    CHECK_FALSE(valid());
}

TEST_CASE("A forecast allows a separate approach but never assigns a moving robot",
          "[start-forecast][ready-allocation]") {
    using namespace assignment;
    Graph g;
    g.map_id = "warehouse";
    g.version = 2;
    g.nodes = {{"A"}, {"B"}, {"X"}, {"L"}, {"P"}, {"T"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AX",0,2,10}, {"AL",0,3,12}, {"BA",1,0,5}, {"BX",1,2,12},
               {"PB",4,1,1}, {"XT",2,5,50}};
    routing::Router router(g, 1.0);
    traffic::GrantWindow window(g, 1.0);
    std::vector<traffic::TrafficOccupant> fleet{
        {"idle",g.map_id,"A",true,false}, {"peer",g.map_id,"P",false,true}};
    std::map<std::string, traffic::ProtectedRoute> held{
        {"peer", {"peer","trip",g.map_id,g.version,{4,1},{4},0,true}}};
    auto old = job("old","X",1000), here = job("here","A",1010);
    here.steps.push_back({"L"});
    std::array jobs{&old, &here};
    std::array starts{Start{"idle",0}, Start{"peer",1,1}};
    routing::Route head{{0,2},{0},10}, departure{{0,3},{1},12};
    ForecastResult expected = ForecastResult::Clear;
    bool stop_allowed = true;
    SECTION("both routes are clear") {}
    SECTION("the next stop is unavailable") { stop_allowed = false; expected = ForecastResult::NoApproach; }
    SECTION("fewer empty metres but a later finish") {
        old.steps.push_back({"T"});
        expected = ForecastResult::Slower;
    }
    const traffic::AssignmentTraffic snapshot(g, fleet, held);
    std::optional<ForecastResult> checked;
    const auto picked = choose_starts(g, router, snapshot, jobs, starts, 1, Turn::Protected,
        [&](auto r, auto j) {
            return projected_cost(g, router, snapshot, starts[r].robot, starts[r].node, 0, *jobs[j]);
        }, [&](const auto& normal, const auto& local, auto costs) {
            checked = review_start(g, router, window, {fleet, held, {}, {}},
                {snapshot, jobs, starts, head, departure, normal, local, costs},
                [&](auto robot, auto) { return robot != "peer" || stop_allowed; });
            return checked == ForecastResult::Clear || checked == ForecastResult::Following;
        });
    CHECK(checked == expected);
    if (expected == ForecastResult::Clear) CHECK(picked == std::vector<std::string>{"idle"});
    else CHECK(picked.empty());
    CHECK(held.at("peer").nodes == std::vector<std::uint32_t>{4,1});
}

TEST_CASE("Only confirmed starts are returned in queue order", "[ready-allocation]") {
    using namespace assignment;
    Graph graph;
    graph.map_id = "warehouse";
    graph.version = 1;
    graph.nodes = {{"P"}, {"Q"}, {"X"}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    graph.edges = {{"PX", 0, 2, 10}, {"QX", 1, 2, 12}, {"QP", 1, 0, 5}};
    routing::Router router(graph, 1.0);
    std::vector<traffic::TrafficOccupant> fleet{
        {"A", graph.map_id, "P", true, false}, {"B", graph.map_id, "Q", true, false}};
    const traffic::AssignmentTraffic snapshot(graph, fleet, {});
    auto old = job("old", "X", 1'000);
    auto local = job("local", "P", 1'010);
    local.steps.push_back({"X"});
    std::array jobs{&old, &local};
    std::array starts{Start{"A", 0}, Start{"B", 1}};
    const auto select = [&](std::size_t idle) {
        return choose_starts(graph, router, snapshot, jobs, starts, idle, Turn::Protected,
            [&](std::size_t r, std::size_t j) {
                REQUIRE(r < idle);
                return projected_cost(graph, router, snapshot, starts[r].robot, starts[r].node, 0, *jobs[j]);
            });
    };
    // Два IDLE получают разные поездки. При одном IDLE назначаем только A.
    CHECK(select(2) == std::vector<std::string>{"B", "A"});
    CHECK(select(1) == std::vector<std::string>{"A"});
    SECTION("same robot twice") { starts[1].robot = "A"; }
    SECTION("another batch") { local.created_at_ms = old.created_at_ms + kReadyMissionAgeGapMs + 1; }
    SECTION("no onward trip") { local.steps.resize(1); }
    SECTION("different priority") { local.priority = 0; }
    CHECK(select(2).empty());
    CHECK(select(1).empty());
}

TEST_CASE("Eight jobs can use the last eight robots in the fleet", "[ready-fleet][ready-allocation]") {
    using namespace assignment;
    const std::size_t n = GENERATE(20, 50, 100);
    CAPTURE(n);
    std::vector<Costs> rows(n);
    for (auto& row : rows) row.fill(ApproachCost{50, 50});
    // Первые роботы тоже подходят. Последние восемь стоят на своих стартах.
    for (std::size_t j = 0; j < 8; ++j)
        rows[n - 1 - j][j] = ApproachCost{0, 0, true};
    const auto plan = allocate(rows, 8);
    REQUIRE(plan);
    CHECK(plan->trips == 0);
    for (std::size_t j = 0; j < 8; ++j)
        CHECK(plan->robot[j] == n - 1 - j);
    CHECK_FALSE(allocate(rows, 9)); // Ограничиваем число заявок.
}

TEST_CASE("One robot cannot take two jobs in the same pass", "[ready-fleet][ready-allocation]") {
    using namespace assignment;
    std::vector<Costs> rows(100);
    rows.back()[0] = rows.back()[1] = ApproachCost{1, 1};
    // Только один робот имеет доступ к обеим целям.
    CHECK_FALSE(allocate(rows, 2));
    rows[94][0] = ApproachCost{2, 2};
    const auto plan = allocate(rows, 2);
    REQUIRE(plan);
    CHECK(plan->robot[0] == 94);
    CHECK(plan->robot[1] == 99);
    CHECK_FALSE(allocate(rows, 0));
    CHECK_FALSE(allocate(rows, 2, 2));
}

TEST_CASE("A peer at the end of the list changes the local start decision",
          "[ready-fleet][ready-allocation]") {
    using namespace assignment;
    const std::size_t n = GENERATE(20, 50, 100);
    CAPTURE(n);
    Graph graph;
    graph.map_id = "warehouse";
    graph.version = 1;
    graph.nodes = {{"P"}, {"X"}};
    graph.edges = {{"PX", 0, 1, 10}};
    std::vector<Start> starts{{"A", 0}};
    std::vector<traffic::TrafficOccupant> fleet{{"A", graph.map_id, "P", true, false}};
    for (std::uint32_t r = 1; r < n; ++r) {
        const auto id = "R" + std::to_string(r + 1);
        const auto from = static_cast<std::uint32_t>(graph.nodes.size());
        graph.nodes.push_back({id});
        graph.edges.push_back({id + "P", from, 0, 5});
        // Только последняя машина выгодно заменяет A для старшей заявки.
        graph.edges.push_back({id + "X", from, 1, r + 1 == n ? 12.0 : 40.0});
        starts.push_back({id, from, 1});
        fleet.push_back({id, graph.map_id, id, true, false});
    }
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    routing::Router router(graph, 1.0);
    const traffic::AssignmentTraffic snapshot(graph, fleet, {});
    auto old = job("old", "X", 1000);
    auto local = job("local", "P", 1010);
    local.steps.push_back({"X"});
    std::array jobs{&old, &local};
    const auto select = [&](std::size_t idle) {
        return choose_starts(graph, router, snapshot, jobs, starts, idle, Turn::Protected,
            [&](std::size_t r, std::size_t j) {
                REQUIRE(r < idle);
                return projected_cost(graph, router, snapshot, starts[r].robot, starts[r].node, 0, *jobs[j]);
            });
    };
    const auto winner = starts.back().robot;
    CHECK(select(n) == std::vector<std::string>{winner, "A"});
    CHECK(select(1) == std::vector<std::string>{"A"}); // Остальные участвуют только в прогнозе.
    std::swap(starts[1], starts.back());
    CHECK(select(n) == std::vector<std::string>{winner, "A"});
    starts[1].edge_seconds = 5;
    CHECK(select(1).empty()); // Выгода исчезла. Уступать нельзя.
}

TEST_CASE("Job masks match exhaustive assignment on small fleets", "[ready-fleet][ready-allocation]") {
    using namespace assignment;
    // Сравниваем с независимым перебором. Для каждого робота разрешена одна заявка.
    for (std::size_t sample = 0; sample < 48; ++sample) {
        const std::size_t count = 2 + sample % 3;
        std::vector<Costs> rows(3 + sample % 4);
        for (std::size_t r = 0; r < rows.size(); ++r) {
            for (std::size_t j = 0; j < count; ++j) {
                const auto k = 17 * sample + (sample + 3) * r + 7 * j + j * r;
                if (k % 5 == 0) continue; // Проезд закрыт.
                rows[r][j] = ApproachCost{double(k % 7), double(k % 9), k % 11 == 0};
            }
        }
        for (const auto fixed : {std::optional<std::size_t>{}, std::optional<std::size_t>{0},
                                 std::optional<std::size_t>{1}}) {
            std::optional<Allocation> reference;
            const auto search = [&](auto&& recurse, std::size_t job, Allocation current) -> void {
                if (job == count) {
                    if (!reference || current.rank() < reference->rank()) reference = current;
                    return;
                }
                for (std::size_t r = 0; r < rows.size(); ++r) {
                    if (!rows[r][job] || (fixed && job == *fixed && r != 0)) continue;
                    if (std::ranges::contains(std::span(current.robot).first(job), r)) continue;
                    auto next = current;
                    next.robot[job] = r;
                    next.seconds += rows[r][job]->seconds;
                    next.metres += rows[r][job]->metres;
                    next.trips += !rows[r][job]->local;
                    recurse(recurse, job + 1, next);
                }
            };
            search(search, 0, {});
            const auto result = allocate(rows, count, fixed);
            CAPTURE(sample, count, fixed);
            REQUIRE(result.has_value() == reference.has_value());
            if (result) {
                CHECK(result->robot == reference->robot);
                CHECK(result->seconds == reference->seconds);
                CHECK(result->metres == reference->metres);
                CHECK(result->trips == reference->trips);
            }
        }
    }
}

TEST_CASE("A rejected assignment keeps the next turn for the mission", "[assignment-priority]") {
    using namespace assignment;
    auto old = job("8", "P", 1'000);
    auto local = job("1", "S", 1'010);
    ReadyTurns turns;
    turns.overtaken(old);
    REQUIRE(turns.get(old) == Turn::Protected);
    CHECK(may_compare(turns.get(old), 1));

    // Проверяем быстрый отказ и отказ после нескольких проходов очереди.
    const auto refresh = [&] {
        turns.refresh([&](const auto& id) { return id == old.id ? &old : nullptr; });
    };
    turns.keep_next(old);
    old.state = "ASSIGNED";
    old.robot_id = "A";
    if (GENERATE(false, true)) {
        refresh();
        refresh();
        REQUIRE(turns.get(old) == Turn::Next);
    }
    old.state = "QUEUED";
    old.robot_id.clear();
    refresh();
    turns.overtaken(old); // Повторный учёт не возвращает право уступить.
    REQUIRE(turns.get(old) == Turn::Next);
    CHECK_FALSE(may_compare(turns.get(old), 1));
    CHECK_FALSE(may_compare(turns.get(old), 2));
    const ReadyPairClock::time_point now{};
    CHECK_FALSE(ready_pair_deadline(now, now, true, turns.get(old)));

    // Робот B свободен. У него на месте есть младшая заявка.
    std::array queue{&old, &local};
    const auto choice = select_ready_mission(queue, turns,
        [&](const Mission& m, double, bool) -> std::optional<PairEstimate> {
            return PairEstimate{1, m.id == old.id ? 12.0 : 0.0};
        });
    REQUIRE(choice.candidate);
    CHECK(choice.offset == 0);
    CHECK(choice.candidate->robot_index == 1);
    CHECK_FALSE(choice.counted_overtake);
}

TEST_CASE("A confirmed start or removal retires only that mission's turn", "[assignment-priority]") {
    using namespace assignment;
    auto old = job("old", "P", 1);
    auto other = job("other", "Q", 2);
    ReadyTurns turns;
    turns.keep_next(old);
    CHECK(turns.get(old) == Turn::Normal); // Без обгона защиты нет.
    turns.overtaken(old);
    turns.keep_next(old);
    turns.overtaken(other);
    old.state = GENERATE("RUNNING", "PAUSED", "CANCELING", "CANCELED", "FAILED", "COMPLETED", "removed");
    CAPTURE(old.state);
    turns.refresh([&](const auto& id) {
        if (id == other.id) return &other;
        return old.state == "removed" ? nullptr : &old;
    });
    CHECK(turns.get(old) == Turn::Normal);
    CHECK(turns.get(other) == Turn::Protected);
}

TEST_CASE("A returned job cannot hide a protected job in the middle", "[assignment-priority]") {
    using namespace assignment;
    auto first = job("first", "P", 1);
    auto back = job("back", "Q", 2);
    auto old = job("old", "R", 3);
    auto local = job("local", "S", 4);
    std::array queue{&first, &back, &old, &local};
    ReadyTurns turns;
    turns.overtaken(old);
    turns.keep_next(old);
    const auto tail = std::span(queue).subspan(1);

    // Свободный выход к старшей проверяем без ограничения по времени
    // подхода к предыдущей заявке. При блокировке можно работать дальше.
    const double seconds = GENERATE(4.0, 12.0);
    bool open = false;
    const auto evaluate = [&](const Mission& m, std::size_t robot, double limit)
            -> std::optional<PairEstimate> {
        if ((robot == 0) != (&m == &first) || (&m == &old && !open)) return {};
        const double eta = &m == &local ? 0.0 : (&m == &old ? seconds : 8.0);
        if (eta >= limit) return {};
        return PairEstimate{robot, eta};
    };
    for (bool available : {false, true}) {
        open = available;
        const std::size_t expected = !open ? 2 : seconds < 8 ? 1 : 0;
        const auto solo = select_ready_mission(tail, turns,
            [&](const Mission& m, double limit, bool) { return evaluate(m, 1, limit); });
        REQUIRE(solo.candidate);
        CHECK(solo.offset == expected);
        const auto pair = select_ready_pair(queue, {0, 1}, evaluate, turns);
        REQUIRE(pair);
        CHECK(pair->second_offset == expected + 1);
        CHECK(turns.get(old) == Turn::Next);
    }
}

TEST_CASE("A fresh batch starts once and releases the moment it can fill the fleet", "[group-finish]") {
    using namespace assignment;
    using namespace std::chrono_literals;
    const auto now = ReadyPairClock::time_point{};
    auto a = job("A", "P", 1000);
    a.steps.push_back({"Q"});
    auto b = a;
    b.id = "B";
    b.created_at_ms = 1050;
    StartBatches batches;
    CHECK_FALSE(batches.until(a, now, 1, 6));
    batches.started(a, now, 1010);
    batches.started(b, now + 50ms, 1060);
    CHECK(batches.until(b, now + 100ms, 1, 5) == now + kReadyPairWait);
    CHECK_FALSE(batches.until(b, now + 200ms, 5, 5));
    CHECK_FALSE(batches.until(b, now + 200ms, 8, 24));
    CHECK_FALSE(batches.until(b, now + 200ms, 1, 1));
    CHECK_FALSE(batches.until(b, now + kReadyPairWait, 1, 5));
    b.priority = 2;
    CHECK_FALSE(batches.until(b, now + 50ms, 1, 5));
    b.priority = 1;
    b.map_id = "other";
    CHECK_FALSE(batches.until(b, now + 50ms, 1, 5));
    b.map_id = a.map_id;
    b.created_at_ms = 999;
    CHECK_FALSE(batches.until(b, now + 50ms, 1, 5));
    batches.expire(now + kReadyPairWait);
    batches.started(a, now + 2s, 3010);
    CHECK_FALSE(batches.until(a, now + 2s, 1, 4));
}

TEST_CASE("Batch assignment leaves existing priority and on-site rules in charge", "[group-finish]") {
    using namespace assignment;
    Graph graph;
    graph.map_id = "warehouse";
    graph.nodes = {{"P"}, {"Q"}, {"R"}, {"S"}};
    graph.node_index = {{"P",0},{"Q",1},{"R",2},{"S",3}};
    auto a = job("A", "P", 1);
    auto b = job("B", "Q", 2);
    a.steps.push_back({"R"});
    b.steps.push_back({"S"});
    const std::array queue{&a, &b};
    std::array<Start, 2> idle{{{"first",2}, {"second",3}}};
    ReadyTurns turns;
    const auto enabled = [&] { return can_group(graph, queue, idle, turns); };
    REQUIRE(enabled());
    SECTION("ready on site") { idle[0].node = 1; }
    SECTION("protected head") { turns.overtaken(a); }
    SECTION("next") { turns.overtaken(b); turns.keep_next(b); }
    SECTION("priority") { b.priority = 2; }
    SECTION("urgent") { a.priority = b.priority = 3; }
    SECTION("manual") { b.requested_robot_id = "first"; }
    SECTION("pickup") { b.steps[1].actions.push_back({{"actionType","pick"}}); }
    SECTION("dependency") { b.steps[0].after_drop_mission_id = "other"; }
    SECTION("one step") { a.steps.pop_back(); }
    SECTION("age") { b.created_at_ms += kReadyMissionAgeGapMs; }
    SECTION("different map") { b.map_id = "other"; }
    SECTION("missing waypoint") { b.steps[0].node_id = "missing"; }
    CHECK_FALSE(enabled());
}

TEST_CASE("Minimize last finish first and total approach distance second", "[group-finish]") {
    using namespace assignment;
    std::vector<Costs> rows(3);
    rows[0][0] = ApproachCost{3, 10};
    rows[1][1] = ApproachCost{3, 10};
    rows[0][1] = ApproachCost{5, 2};
    rows[1][0] = ApproachCost{5, 2};
    rows[2][2] = ApproachCost{1, 1};
    const auto early = group_finish(rows, std::array{0., 0.});
    REQUIRE(early);
    CHECK(early->seconds == 3);
    CHECK(early->jobs.metres == 20);
    // Длинный третий шаг уравнял время финиша. Теперь выгодна другая пара.
    const std::array later{0., 0., 20.};
    const auto plan = group_finish(rows, later);
    REQUIRE(plan);
    CHECK(plan->seconds == 21);
    CHECK(plan->jobs.metres == 5);
    CHECK(plan->jobs.robot[0] == 1);
    CHECK(plan->jobs.robot[1] == 0);
    rows[2][2].reset();
    CHECK_FALSE(group_finish(rows, later));
    rows[2][2] = ApproachCost{std::numeric_limits<double>::quiet_NaN(), 1};
    CHECK_FALSE(group_finish(rows, later));
    rows.resize(30);
    rows[29][2] = ApproachCost{4, 1};
    REQUIRE(group_finish(rows, later));
    CHECK(group_finish(rows, later)->jobs.robot[2] == 29);
    CHECK_FALSE(group_finish(rows, std::array{0., -1.}));
    CHECK_FALSE(group_finish(rows, std::array<double, kReadyMissionWindow + 1>{}));
}

TEST_CASE("Batch matching agrees with all permutations on sparse directed costs", "[group-finish]") {
    using namespace assignment;
    for (std::size_t n = 2; n <= 5; ++n) {
        for (std::size_t seed = 0; seed < 24; ++seed) {
            CAPTURE(n, seed);
            std::vector<Costs> rows(n + 1);
            std::vector<double> later(n);
            std::vector<std::size_t> order;
            for (std::size_t r = 0; r <= n; ++r) {
                order.push_back(r);
                for (std::size_t j = 0; j < n; ++j) {
                    const auto v = (seed + 3*r + 7*j + 2*r*j) % 17;
                    later[j] = double((j + seed) % 8);
                    if (v % 4) rows[r][j] = ApproachCost{double(v % 6), double(v % 7)};
                }
            }
            std::optional<std::tuple<double,double,double>> best;
            do {
                double finish = 0, distance = 0, approach = 0;
                bool ok = true;
                for (std::size_t j = 0; j < n; ++j) {
                    const auto& c = rows[order[j]][j];
                    if (!c) { ok = false; break; }
                    finish = std::max(finish, c->seconds + later[j]);
                    distance += c->metres;
                    approach += c->seconds;
                }
                const auto score = std::tuple{finish, distance, approach};
                if (ok && (!best || score < *best)) best = score;
            } while (std::next_permutation(order.begin(), order.end()));
            const auto plan = group_finish(rows, later);
            REQUIRE(bool(plan) == bool(best));
            if (plan) CHECK(std::tuple{plan->seconds, plan->jobs.metres, plan->jobs.seconds} == *best);
        }
    }
}

TEST_CASE("Only a confirmed local finish with a real time advantage can delay a remote approach",
          "[arrival-wait][ready-missions]") {
    using namespace std::chrono;
    using namespace assignment;
    namespace v = fms::v1;
    Graph g;
    g.map_id = "warehouse";
    g.version = 2;
    g.nodes = {{"A"}, {"B"}, {"C"}, {"D"}};
    g.node_index = {{"A", 0}, {"B", 1}, {"C", 2}, {"D", 3}};
    g.edges = {{"AB", 0, 1, 5}, {"BC", 1, 2, 20}};
    routing::Router router(g, 1);
    auto m = job("new", "B", 0);
    m.steps.push_back({"C"});
    Start incoming{"robot", 1, 5};
    v::RobotStatus s;
    s.set_connection(v::CONNECTION_STATE_ONLINE);
    s.set_operating_mode(v::OPERATING_MODE_AUTOMATIC);
    s.mutable_safety()->set_emergency_stop(v::EMERGENCY_STOP_NONE);
    s.set_robot_id("robot");
    s.set_mission_id("previous");
    s.set_localized(true);
    s.set_driving(true);
    s.mutable_pose()->set_map_id(g.map_id);
    s.set_last_node_id("A");
    s.mutable_observed_order()->set_order_id("previous-s0");
    s.mutable_observed_order()->set_update_id(4);

    const auto t = ReadyPairClock::time_point{};
    auto drive = 24.;
    const auto start = [&] { return ArrivalWait::begin(g, router, m, incoming, s, drive, t); };
    auto hold = start();
    REQUIRE(hold);
    REQUIRE(hold->deadline == t + 8s);
    const auto review = [&](auto dt, bool confirmed = true) {
        return hold->review(g, s, confirmed, drive, t + dt);
    };
    SECTION("same State cannot reset the original time limit") {
        CHECK(review(1s) == t + 8s);
        CHECK(review(7999ms) == t + 8s);
        CHECK_FALSE(review(8s));
    }
    SECTION("the two streams can arrive in either order") {
        CHECK(review(2s, false) == t + 2500ms);
        CHECK(review(2350ms, false) == t + 2500ms);
        CHECK(review(2400ms) == t + 8s);
        CHECK(review(7800ms, false) == t + 8s);
        CHECK_FALSE(review(8s, false));
    }
    SECTION("a timer wake sees progress even if it did not wake the queue itself") {
        CHECK(review(2s, false) == t + 2500ms);
        // MoveProgress догнал State. Следующий вызов произошёл по таймеру.
        CHECK(review(2501ms) == t + 8s);
        CHECK_FALSE(review(8s));
    }
    SECTION("a stopped robot cannot keep a job by repeating the same State") {
        s.set_driving(false);
        CHECK_FALSE(start());
        CHECK(review(1s, false) == t + 1500ms);
        CHECK(review(1400ms, false) == t + 1500ms);
        CHECK_FALSE(review(1500ms, false));
        s.set_driving(true);
        CHECK_FALSE(review(1501ms));
    }
    SECTION("another available robot can get there sooner") {
        drive = 3;
        CHECK_FALSE(review(4s));
    }
    SECTION("an error or pause needs no synchronization delay") {
        SECTION("paused") { s.set_paused(true); }
        SECTION("lost connection") { s.set_connection(v::CONNECTION_STATE_OFFLINE); }
        SECTION("safety field") { s.mutable_safety()->set_field_violation(true); }
        SECTION("error") { s.add_errors(); }
        SECTION("not localized") { s.set_localized(false); }
        SECTION("map switch") { s.mutable_pose()->set_map_id("other"); }
        SECTION("new map version") { ++g.version; }
        SECTION("different owner") { s.set_robot_id("other"); }
        SECTION("different order") { s.mutable_observed_order()->set_order_id("other-s0"); }
        SECTION("new revision") { s.mutable_observed_order()->set_update_id(5); }
        SECTION("manual mode") { s.set_operating_mode(v::OPERATING_MODE_MANUAL); }
        CHECK_FALSE(review(200ms, false));
    }
    SECTION("reject waiting before a job becomes eligible") {
        SECTION("manual assignment") { m.requested_robot_id = "robot"; }
        SECTION("urgent") { m.priority = 2; }
        SECTION("service") { m.yield_from = "A"; }
        SECTION("single step") { m.steps.pop_back(); }
        SECTION("action") { m.steps.back().actions.push_back({{"actionType", "pick"}}); }
        SECTION("dependency") { m.steps.front().after_drop_mission_id = "other"; }
        SECTION("no departure") { m.steps.back().node_id = "B"; }
        SECTION("unreachable departure") { m.steps.back().node_id = "D"; }
        SECTION("different map") { m.map_id = "another"; }
        SECTION("two approaches") { g.nodes[1].station = true; g.nodes[1].interaction_nodes = {1, 2}; }
        SECTION("different target") { incoming.node = 2; }
        SECTION("no progress") { incoming.edge_seconds = 0; }
        SECTION("no finite time") { incoming.edge_seconds = std::numeric_limits<double>::infinity(); }
        SECTION("no saving") { drive = 8; }
        SECTION("unknown driving time") { drive = std::numeric_limits<double>::quiet_NaN(); }
        SECTION("exceeds window") { incoming.edge_seconds = 12.001; }
        CHECK_FALSE(start());
    }
    SECTION("at most 15 s including the margin") {
        incoming.edge_seconds = 12;
        auto last = start();
        REQUIRE(last);
        CHECK(last->deadline == t + 15s);
    }
    CHECK(m.robot_id.empty());
    CHECK(m.state == "QUEUED");
}
