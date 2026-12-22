#include <catch2/catch_test_macros.hpp>

#include "fms_types.pb.h"
#include "missions/WorkPoint.hpp"
#include "traffic/FixedRouteGate.hpp"
#include "traffic/TransitYield.hpp"

#include <array>

namespace {

Mission job(std::string id, std::int64_t created) {
    Mission mission;
    mission.id = std::move(id);
    mission.name = mission.id;
    mission.map_id = "warehouse";
    mission.steps.push_back({"X"});
    mission.step_states.resize(1);
    mission.created_at_ms = mission.updated_at_ms = created;
    return mission;
}

MissionStep action_at(std::string node, const char* action, const char* load) {
    return {std::move(node), {{{"actionType", action},
        {"actionParameters", {{{"key", "loadId"}, {"value", load}}}}}}};
}

} // namespace

TEST_CASE("Three robots can approach one destination and arrive in queue order", "[work-point]") {
    auto first = job("first", 10);
    auto second = job("second", 20);
    auto third = job("third", 30);
    const std::array active{&third, &first, &second};

    // Сначала закрепляем робота за головой очереди, даже если другому ехать ближе.
    CHECK_FALSE(work_point::can_assign_move(second, active));
    first.state = "ASSIGNED";
    CHECK(work_point::can_assign_move(second, active));
    second.state = "ASSIGNED";
    CHECK(work_point::can_assign_move(third, active));
    third.state = "ASSIGNED";

    // Все трое уже назначены. Въезд в общую точку остаётся последовательным.
    CHECK(work_point::first_move(first, 0, active).first == &first);
    CHECK(work_point::first_move(second, 0, active).first == &first);
    CHECK(work_point::first_move(third, 0, active).first == &first);
    first.state = "COMPLETED";
    CHECK(work_point::first_move(second, 0, active).first == &second);
    CHECK(work_point::first_move(third, 0, active).first == &second);
    second.state = "COMPLETED";
    CHECK(work_point::first_move(third, 0, active).first == &third);
}

TEST_CASE("An issued arrival keeps its turn when a late priority mission arrives", "[work-point]") {
    auto first = job("first", 10);
    auto urgent = job("urgent", 50);
    urgent.priority = 3;
    const std::array active{&first, &urgent};
    first.state = "RUNNING";
    // Пока новая заявка ждёт робота, она не участвует в выборе въезда.
    CHECK_FALSE(work_point::first_move(first, 0, active).contested);
    urgent.state = "ASSIGNED";
    CHECK(work_point::first_move(first, 0, active).first == &urgent);
    const auto issued = [&](const Mission& mission, std::size_t) -> work_point::QueuePosition {
        return {.issued = &mission == &first};
    };
    CHECK(work_point::first_move(urgent, 0, active, issued).first == &first);
    urgent.map_id = "another-map";
    CHECK(work_point::first_move(first, 0, active).first == &first);
}

TEST_CASE("A later mission can reach a shared point first", "[work-point][work-point-arrival]") {
    auto early = job("early", 10);
    auto late = job("late", 20);
    early.priority = 2;
    late.steps.push_back({"Y"});
    late.step_states.resize(2);
    early.state = late.state = "RUNNING";
    early.current_step = late.current_step = 0;
    const std::array active{&early, &late};
    work_point::ApproachArrival early_arrival, late_arrival;
    constexpr traffic::GrantWait::Position approach{0, 1, 3};
    constexpr std::uint64_t epoch = 5;
    bool early_issued = false;
    const auto position = [&](const Mission& mission, std::size_t step) -> work_point::QueuePosition {
        if (step != 0) return {};
        if (&mission == &early) return {early_issued, early_arrival.at(approach, epoch)};
        return {false, late_arrival.at(approach, epoch)};
    };

    // Два робота могут подъезжать. Общий въезд ждёт подтверждённой остановки.
    const auto initial = work_point::first_move(early, 0, active, position);
    CHECK(initial.contested);
    CHECK_FALSE(initial.allows_entry(early, false));
    late_arrival.observe(approach, epoch, 1000);
    early_arrival.observe(approach, epoch, 1200);
    late_arrival.observe(approach, epoch, 1300);
    const auto winner = work_point::first_move(early, 0, active, position);
    CHECK(winner.allows_entry(late, true));
    CHECK_FALSE(winner.allows_entry(early, true));

    // Уже выданный въезд сохраняется и при более раннем прибытии другого робота.
    early_issued = true;
    CHECK(work_point::first_move(late, 0, active, position).first == &early);

    // При следующем шаге двухшаговой миссии очередь по старой цели уже свободна.
    early_issued = false;
    late.current_step = 1;
    CHECK(work_point::first_move(early, 0, active, position).allows_entry(early, false));
    late.current_step = 0;
    late.steps[0].actions.push_back({{"actionType", "wait"}});
    CHECK_FALSE(work_point::first_move(early, 0, active, position).contested);
}

TEST_CASE("Only the lone moving leader can enter a shared goal early",
          "[work-point][rolling-point]") {
    // У лидера A–P в base. Сосед едет B–C–D к тому же въезду X.
    Graph g;
    g.nodes = {{"A"}, {"P"}, {"X"}, {"Q"}, {"B"}, {"C"}, {"D"}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AP",0,1,1}, {"PX",1,2,1}, {"XQ",2,3,1},
               {"BC",4,5,1}, {"CD",5,6,1}, {"DX",6,2,1}};
    const traffic::GrantWindow window(g, 1);
    const std::vector<std::string> own{"A","P","X","Q"}, other{"B","C","D","X","Q"};
    work_point::EntryPath lead{own, 2, true};
    std::vector<work_point::EntryPath> peers{{other, 3, true}};
    std::string_view blocked;
    const auto allowed = [&] {
        return work_point::rolling_entry(g, window, lead, peers,
            [&](auto node) { return node != blocked; });
    };
    REQUIRE(allowed());
    SECTION("one near peer restores normal arrival order") {
        // Третий робот уже на последнем ребре перед въездом.
        peers.push_back({std::span(other).subspan(1), 2, true});
        CHECK_FALSE(allowed());
        peers.back() = {std::span(other).subspan(2), 1, false};
        CHECK_FALSE(allowed());
    }
    SECTION("keep issued entry and incomplete state protected") {
        // Между расчётом и записью сосед получил X. Цель Q пока свободна.
        peers.front().released = other.size() - 1;
        CHECK_FALSE(allowed());
        peers.front().released = other.size();
        CHECK_FALSE(allowed());
        peers.front().released = 0;
        CHECK_FALSE(allowed());
        peers.clear();
        CHECK_FALSE(allowed());
    }
    SECTION("do not merge two different physical destinations") {
        const std::vector<std::string> alternative{"B","C","D","X","P"};
        peers.front() = {alternative, 1, false};
        CHECK_FALSE(allowed());
    }
    SECTION("wait for a matching approach") {
        lead.driving = false;
        CHECK_FALSE(allowed());
        lead = {own, 3, true};
        CHECK_FALSE(allowed());
    }
    SECTION("do not ignore another route or an earlier crossing") {
        for (auto node : {"P","X","Q"}) {
            blocked = node;
            CHECK_FALSE(allowed());
        }
        blocked = {};
        const std::vector<std::string> crossing{"P","B","C","D","X","Q"};
        peers.front() = {crossing, 1, false};
        CHECK_FALSE(allowed());
    }
}

TEST_CASE("An arrival belongs to a final approach and one confirmed attempt", "[work-point][work-point-arrival]") {
    Graph graph;
    graph.nodes = {{"far"}, {"first-junction"}, {"wait"}, {"entrance"}, {"goal"}, {"side-a"}, {"side-b"}};
    for (std::uint32_t node = 0; node < graph.nodes.size(); ++node) {
        graph.node_index.emplace(graph.nodes[node].id, node);
    }
    const auto road = [&](std::uint32_t from, std::uint32_t to) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, 1});
        graph.edges.push_back({std::to_string(graph.edges.size()), to, from, 1});
    };
    road(0, 1);
    road(1, 2);
    road(1, 5);
    road(2, 3);
    road(3, 4);
    road(3, 6);
    const traffic::GrantWindow window(graph, 1);
    const std::array<std::string, 5> tail{"far", "first-junction", "wait", "entrance", "goal"};

    // До отдельного перекрёстка ещё надо доехать. Из wait начинается въезд к цели.
    CHECK_FALSE(work_point::final_approach(graph, window, tail));
    CHECK(work_point::final_approach(graph, window, std::span(tail).subspan(2)));

    work_point::ApproachArrival arrival;
    constexpr traffic::GrantWait::Position first{0, 1, 2};
    constexpr traffic::GrantWait::Position retried{0, 2, 2};
    arrival.observe(first, 1, 1000);
    arrival.observe(first, 1, 1100);
    CHECK(arrival.at(first, 1) == 1000);
    CHECK_FALSE(arrival.at(first, 2));
    CHECK_FALSE(arrival.at(retried, 1));
    arrival.observe(retried, 2, 1500);
    CHECK(arrival.at(retried, 2) == 1500);
    arrival.reset();
    CHECK_FALSE(arrival.at(retried, 2));
}

TEST_CASE("A parked robot can serve a new visit after the previous queue", "[work-point]") {
    // Эта запись восстанавливается из подтверждённой завершённой миссии.
    const work_point::Visit last{"warehouse", "X", 30};
    auto queued = job("queued", 20);
    CHECK(work_point::already_served(queued, 0, &last));
    CHECK_FALSE(work_point::already_served(job("later", 40), 0, &last));
    const std::array active{&queued};
    CHECK(work_point::already_served(job("later", 40), 0, &last, active));
    queued.steps.front().node_id = "Y";
    CHECK_FALSE(work_point::already_served(queued, 0, &last));
    CHECK_FALSE(work_point::already_served(queued, 0, nullptr));
}

TEST_CASE("A shared point approach keeps a usable exit for the first robot",
          "[work-point][shared-point-approach]") {
    constexpr std::uint32_t point = 0, entrance = 1, junction = 2, start = 3, parking = 4;
    constexpr std::uint32_t wait_at = 5, east_parking = 6, far = 7, turn = 8;
    Graph graph;
    graph.map_id = "warehouse";
    graph.version = 1;
    graph.nodes = {{"work", 0, 8}, {"entry", 0, 4}, {"junction", 0, 0},
                   {"start", -4, 0}, {"west", -8, 0}, {"wait", 4, 0},
                   {"east", 8, 0}, {"far", 8, 4}, {"turn", 4, 4}};
    for (std::uint32_t i = 0; i < graph.nodes.size(); ++i)
        graph.node_index.emplace(graph.nodes[i].id, i);
    const auto road = [&](std::uint32_t from, std::uint32_t to) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, 4});
        return static_cast<std::uint32_t>(graph.edges.size() - 1);
    };
    const auto both = [&](std::uint32_t from, std::uint32_t to) {
        const auto edge = road(from, to);
        road(to, from);
        return edge;
    };
    both(point, entrance);
    both(entrance, junction);
    const auto join = both(start, junction);
    both(start, parking);
    const auto stage = both(junction, wait_at);
    both(wait_at, east_parking);
    road(east_parking, far);
    road(far, turn);
    road(turn, entrance);
    routing::Router router(graph, 1.0);
    const traffic::GrantWindow window(graph, 1.0);

    const traffic::ProtectedRoute own{"follower", "follower/0/s0", graph.map_id, graph.version, {start}, {}, 0};
    const std::map<std::string, traffic::ProtectedRoute> held{
        {own.robot, own}, {"first", {"first", "first/0/s1", graph.map_id, graph.version, {point}, {}, 0}}};
    std::vector<traffic::TrafficOccupant> fleet{
        {"follower", graph.map_id, "start", true, true, 0.3},
        {"first", graph.map_id, "work", true, true, 0.3}};
    const std::array goals{point};
    auto expected = std::size_t{2};
    bool exit_before_approach = true;
    SECTION("the approach frees the western exit and ends at the eastern stop") {}
    SECTION("a parked robot blocks the western exit") {
        fleet.push_back({"parked", graph.map_id, "west", true, false, 0.3});
        expected = 0;
    }
    SECTION("both exits are already occupied") {
        fleet.push_back({"parked-west", graph.map_id, "west", true, false, 0.3});
        fleet.push_back({"parked-east", graph.map_id, "east", true, false, 0.3});
        exit_before_approach = false;
        expected = 0;
    }

    // Сначала проверяем сами рёбра по текущему парку. Снимок для выезда
    // отвечает на другой вопрос: куда первый сможет уехать после подъезда.
    const std::array bases{own, held.at("first")};
    auto approach = own;
    approach.nodes = {start, junction, wait_at};
    approach.edges = {join, stage};
    REQUIRE(traffic::FixedRouteGate{}.check(graph, fleet, bases, approach).granted);
    const work_point::DepartureTraffic snapshot{fleet, held, goals, {}};
    const auto before = work_point::departure_with_traffic(graph, router, window, point, "first", snapshot);
    CHECK(before.has_value() == exit_before_approach);
    if (before) CHECK(before->nodes.back() == east_parking);
    const auto after = work_point::departure_with_traffic(graph, router, window, point, "first",
        snapshot, traffic::ProjectedStop{own.robot, wait_at});
    const auto boundary = window.junction_end(own.nodes, approach.nodes, 2, false, [&](auto index) {
        return index == 2 && after.has_value();
    });
    REQUIRE(boundary);
    CHECK(*boundary == expected);
    if (after) {
        CHECK(after->nodes == std::vector<std::uint32_t>{point, entrance, junction, start, parking});
        auto exit = held.at("first");
        exit.nodes = after->nodes;
        exit.edges = after->edges;
        // Прогноз разрешает только подъезд. Старый узел закрыт до State.
        CHECK_FALSE(traffic::FixedRouteGate{}.check(graph, fleet, bases, exit).granted);
        auto arrived = bases;
        arrived.front().nodes = {wait_at};
        fleet.front().node = "wait";
        CHECK(traffic::FixedRouteGate{}.check(graph, fleet, arrived, exit).granted);
    }
}

TEST_CASE("Handoff requires a confirmed drop for the same load and point", "[work-point]") {
    auto sender = job("sender", 10);
    auto receiver = job("receiver", 20);
    sender.steps.front() = action_at("X", "drop", "pallet-01");
    receiver.steps.front() = action_at("X", "pick", "pallet-01");
    receiver.steps.front().after_drop_mission_id = sender.id;

    // Перед перезапуском и после него это ссылка на ту же выгрузку.
    CHECK(work_point::drop_source(mission_from_json(mission_json(receiver)).steps.front()) == sender.id);
    CHECK(work_point::supplies(sender, receiver, 0, false));
    CHECK_FALSE(work_point::supplies(sender, receiver, 0, true));
    sender.step_states.front().state = "COMPLETED";
    sender.step_states.front().actions = {{{"actionType", "drop"}, {"status", "FAILED"}}};
    CHECK_FALSE(work_point::supplies(sender, receiver, 0, true));
    sender.step_states.front().actions.front()["status"] = "FINISHED";
    CHECK(work_point::supplies(sender, receiver, 0, true));
    receiver.steps.front() = action_at("X", "pick", "pallet-02");
    CHECK_FALSE(work_point::supplies(sender, receiver, 0, true));
    receiver.steps.front() = action_at("Y", "pick", "pallet-01");
    CHECK_FALSE(work_point::supplies(sender, receiver, 0, true));
}

TEST_CASE("Load actions use the robot's cargo and declared load slots", "[work-point]") {
    auto pick = job("pick", 10);
    auto drop = job("drop", 20);
    pick.steps.front() = action_at("X", "pick", "pallet-01");
    drop.steps.front() = action_at("X", "drop", "pallet-01");
    fms::v1::RobotStatus robot;
    robot.set_load_slots(0);
    CHECK_FALSE(work_point::load_fits(pick, robot));
    robot.set_load_slots(1);
    CHECK(work_point::load_fits(pick, robot));
    CHECK_FALSE(work_point::load_fits(drop, robot));
    robot.add_loads()->set_load_id("pallet-02");
    CHECK_FALSE(work_point::load_fits(drop, robot));
    robot.mutable_loads(0)->set_load_id("pallet-01");
    CHECK(work_point::load_fits(drop, robot));
    CHECK_FALSE(work_point::load_fits(pick, robot));
    robot.set_load_slots(2);
    CHECK(work_point::load_fits(pick, robot));
    robot.clear_loads();
    pick.steps.push_back(drop.steps.front());
    CHECK(work_point::load_fits(pick, robot));
}

TEST_CASE("A departure uses the nearest free parking spot while preserving the entrance", "[work-point]") {
    constexpr std::uint32_t point = 0, entrance = 1, approach = 2, near = 3, far = 4;
    Graph graph;
    graph.nodes.resize(5);
    const auto road = [&](std::uint32_t from, std::uint32_t to, double meters) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, meters});
        graph.edges.push_back({std::to_string(graph.edges.size()), to, from, meters});
    };
    road(point, entrance, 1);
    road(entrance, approach, 1);
    road(entrance, near, 1);
    road(entrance, far, 2);
    routing::Router router(graph, 1);
    traffic::GrantWindow window(graph, 1);
    const std::array goals{point, approach};

    const auto closest = work_point::departure(graph, router, window, point, {}, goals, {});
    REQUIRE(closest);
    const std::vector<std::uint32_t> expected{point, entrance, near};
    CHECK(closest->nodes == expected);

    const std::array continuation{traffic::ParkingContinuation{entrance, near}};
    const auto other = work_point::departure(graph, router, window, point, {}, goals, continuation);
    REQUIRE(other);
    CHECK(other->nodes.back() == far);

    // Текущий узел ожидающего робота занят им самим. Его проезд к near
    // остаётся в проверке даже при таком действующем резерве.
    const std::array held_approach{approach};
    const std::array from_approach{traffic::ParkingContinuation{approach, near}};
    const auto outside_path = work_point::departure(graph, router, window, point, held_approach, goals, from_approach);
    REQUIRE(outside_path);
    CHECK(outside_path->nodes.back() == far);

    const std::array occupied{entrance};
    CHECK_FALSE(work_point::departure(graph, router, window, point, occupied, goals, {}));

    // Даже после FINISHED погрузке нужен подтверждённый выезд из кармана.
    const std::array arrivals{point};
    CHECK_FALSE(work_point::approach_cleared(window, arrivals, point, {}));
    CHECK_FALSE(work_point::approach_cleared(window, arrivals, entrance, {}));
    CHECK_FALSE(work_point::approach_cleared(window, arrivals, near, occupied));
    CHECK(work_point::approach_cleared(window, arrivals, near, {}));
}

TEST_CASE("A departure leaves parking clear of later mission goals", "[work-point][work-point-parking]") {
    constexpr std::uint32_t point = 0, entrance = 1, first = 2, next = 3, parking = 4;
    Graph graph;
    graph.map_id = "warehouse";
    graph.nodes = {{"work"}, {"entrance"}, {"first-step"}, {"later-step"}, {"parking"}};
    for (std::uint32_t node = 0; node < graph.nodes.size(); ++node) {
        graph.node_index.emplace(graph.nodes[node].id, node);
    }
    const auto road = [&](std::uint32_t from, std::uint32_t to, double meters) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, meters});
        graph.edges.push_back({std::to_string(graph.edges.size()), to, from, meters});
    };
    road(point, entrance, 1);
    road(entrance, first, 1);
    road(entrance, next, 1);
    road(entrance, parking, 3);
    routing::Router router(graph, 1);
    traffic::GrantWindow window(graph, 1);

    // Как в заезде v10, заявка ждёт робота, а ближайшая стоянка нужна её второму шагу.
    auto queued = job("queued", 10);
    queued.steps = {{"first-step"}, {"later-step"}};
    queued.step_states.resize(queued.steps.size());
    const std::array active{&queued};
    const std::array first_step_only{first};
    const auto old_choice = work_point::departure(graph, router, window, point, {}, first_step_only, {});
    REQUIRE(old_choice);
    CHECK(old_choice->nodes.back() == next);

    const auto goals = work_point::remaining_arrival_nodes(graph, active, "departing");
    const auto path = work_point::departure(graph, router, window, point, {}, goals, {});
    REQUIRE(path);
    CHECK(path->nodes.back() == parking);

    // Когда другая стоянка занята, робот ждёт свободного места для отъезда.
    const std::array occupied{parking};
    CHECK_FALSE(work_point::departure(graph, router, window, point, occupied, goals, {}));
}

TEST_CASE("Parking protects physical arrivals of unfinished steps", "[work-point][work-point-parking]") {
    Graph graph;
    graph.map_id = "warehouse";
    graph.nodes = {{"first-step"}, {"dock-left"}, {"dock-right"}};
    graph.nodes.push_back({.id = "dock", .station = true, .interaction_nodes = {1, 2}});
    graph.node_index = {{"first-step", 0}, {"dock-left", 1}, {"dock-right", 2}, {"dock", 3}};

    auto running = job("running", 10);
    running.steps = {{"first-step"}, {"dock"}};
    running.step_states.resize(running.steps.size());
    running.step_states.front().state = "COMPLETED";
    running.state = "RUNNING";
    running.current_step = 1;
    auto foreign = job("foreign", 20);
    foreign.steps.front().node_id = "first-step";
    foreign.map_id = "another-map";
    auto finished = job("finished", 30);
    finished.steps.front().node_id = "first-step";
    finished.state = "COMPLETED";
    auto own = job("own", 40);
    own.steps.front().node_id = "first-step";
    own.robot_id = "departing";
    const std::array active{&running, &foreign, &finished, &own};

    // Для станции учитываем реальные точки подъезда. Пройденный шаг освобождён.
    const std::vector<std::uint32_t> dock_arrivals{1, 2};
    CHECK(work_point::remaining_arrival_nodes(graph, active, "departing") == dock_arrivals);

    // Если отмена началась на первом шаге, сохраняем его цель до подтверждения.
    running.state = "CANCELING";
    running.current_step = 0;
    running.step_states.front().state = "RUNNING";
    const std::vector<std::uint32_t> current_goal{0};
    CHECK(work_point::remaining_arrival_nodes(graph, active, "departing") == current_goal);
}

TEST_CASE("A shared work point admits the first visit if the stopped robots leave a departure",
          "[work-point][work-point-queue-exit]") {
    constexpr std::uint32_t point = 0, entrance = 1, first = 2, wait_b = 3, wait_c = 4;
    constexpr std::uint32_t pocket = 5, behind_b = 6, behind_c = 7;
    Graph graph;
    graph.nodes.resize(8);
    const auto road = [&](std::uint32_t from, std::uint32_t to) {
        graph.edges.push_back({std::to_string(graph.edges.size()), from, to, 1});
        graph.edges.push_back({std::to_string(graph.edges.size()), to, from, 1});
    };
    // Как в кадре v10, два робота ждут в соседних коридорах.
    // После въезда первого та ветка, с которой он приехал, годится для выезда.
    road(point, entrance);
    road(entrance, first);
    road(first, pocket);
    road(entrance, wait_b);
    road(wait_b, behind_b);
    road(entrance, wait_c);
    road(wait_c, behind_c);
    routing::Router router(graph, 1);
    traffic::GrantWindow window(graph, 1);
    REQUIRE(window.inside_corridor(wait_b));
    REQUIRE(window.inside_corridor(wait_c));

    auto lead = job("lead", 10);
    auto peer_b = job("peer-b", 20);
    auto peer_c = job("peer-c", 30);
    lead.state = peer_b.state = peer_c.state = "RUNNING";
    const std::array active{&lead, &peer_b, &peer_c};
    REQUIRE(work_point::first_move(lead, 0, active).first == &lead);
    CHECK(work_point::first_move(peer_b, 0, active).first == &lead);
    CHECK(work_point::first_move(peer_c, 0, active).first == &lead);

    const std::array waiters{
        traffic::ParkingContinuation{wait_b, point, work_point::same_move_queue(lead, 0, peer_b)},
        traffic::ParkingContinuation{wait_c, point, work_point::same_move_queue(lead, 0, peer_c)}};
    CHECK_FALSE(traffic::parking_blocks_exit(router, point, {}, waiters));

    const std::array goals{point};
    const std::array occupied{wait_b, wait_c};
    const auto exit = work_point::departure(graph, router, window, point, occupied, goals, waiters);
    REQUIRE(exit);
    const std::vector<std::uint32_t> expected{point, entrance, first, pocket};
    CHECK(exit->nodes == expected);

    // Если ожидание занимает ещё и единственную ветку выезда, поставить первого в карман нельзя.
    const std::array all_arms_held{first, wait_b, wait_c};
    CHECK_FALSE(work_point::departure(graph, router, window, point, all_arms_held, goals, waiters));
}

TEST_CASE("The queue exception applies only to the same final point", "[work-point][work-point-queue-exit]") {
    constexpr std::uint32_t approach = 0, point = 1, onward = 2;
    Graph graph;
    graph.nodes.resize(3);
    graph.edges = {{"in", approach, point, 1}, {"through", point, onward, 1}};
    routing::Router router(graph, 1);
    const std::array queued{traffic::ParkingContinuation{approach, point, true}};
    const std::array transit{traffic::ParkingContinuation{approach, onward, true}};
    const std::array service{traffic::ParkingContinuation{approach, point}};

    CHECK_FALSE(traffic::parking_blocks_exit(router, point, {}, queued));
    CHECK(traffic::parking_blocks_exit(router, point, {}, transit) == std::size_t{0});
    CHECK(traffic::parking_blocks_exit(router, point, {}, service) == std::size_t{0});
}

TEST_CASE("A directed exit can skip a temporary pocket only with a legal stop",
          "[route-return][work-point]") {
    // A → X → P → J → B → G. Из J можно убрать робота в K.
    // Из K разрешён только обратный путь в J. У B сейчас другой робот.
    Graph g;
    g.map_id = "dock";
    g.version = 3;
    g.nodes = {{"A",0,0},{"X",4,0},{"P",8,0},{"J",12,0},
               {"B",16,0},{"G",20,0},{"K",12,4},{"F",4,4}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AX",0,1,4},{"XA",1,0,4},{"FX",7,1,4},{"XP",1,2,4},{"PX",2,1,4},
               {"PJ",2,3,4},{"JP",3,2,4},{"JB",3,4,4},{"BG",4,5,4},{"JK",3,6,4},{"KJ",6,3,4}};
    routing::Router router(g, 1);
    traffic::GrantWindow window(g, 1);
    Mission m{.id="m", .map_id=g.map_id, .steps={{"A"}, {"G"}}};
    std::array fleet{traffic::TrafficOccupant{"one","dock","A",true,false,0.3},
                     traffic::TrafficOccupant{"two","dock","B",true,true,0.3}};
    std::map<std::string, traffic::ProtectedRoute> held{{"two", {"two","q","dock",3,{4},{},0}}};
    std::vector<std::uint32_t> goals;
    std::vector<traffic::ParkingContinuation> exits;
    bool use_pocket = false;
    SECTION("P is free") {}
    SECTION("P is another job's goal") { goals.push_back(2); use_pocket = true; }
    SECTION("P closes the only exit from F") { exits.push_back({7,5}); use_pocket = true; }
    SECTION("B is a final parking reservation") { held.at("two").terminal_parking = true; use_pocket = true; }
    const auto path = work_point::follow_up_route(m, g, router, window, 0, "one",
        {fleet, held, goals, exits}, [](auto v) { return v == 2; });
    REQUIRE(path);
    if (use_pocket) CHECK(path->nodes == std::vector<std::uint32_t>{0,1,2,3,6,3,4,5});
    else CHECK(path->nodes == std::vector<std::uint32_t>{0,1,2,3,4,5});
}

TEST_CASE("A local mission can start on the clear part of the next step",
          "[work-point][partial-route]") {
    // A — X — P — B → G. Из F есть въезд в X. На B пока стоит сосед.
    // X надо освободить. P годится для ожидания только при свободном выезде.
    Graph g;
    g.map_id = "dock";
    g.version = 2;
    g.nodes = {{"A",0,0},{"X",4,0},{"P",8,0},{"B",12,0},{"G",16,0},{"F",4,4},{"Y",10,-8}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    g.edges = {{"AX",0,1,4},{"XA",1,0,4},{"FX",5,1,4},{"XP",1,2,4},{"PX",2,1,4},
               {"PB",2,3,4},{"BP",3,2,4},{"BG",3,4,4}};
    Mission job{.id="visit", .map_id=g.map_id, .steps={{"A"},{"G"}}};
    std::vector<traffic::TrafficOccupant> fleet{{"one","dock","A",true,false,0.3},
                                               {"two","dock","B",true,true,0.3}};
    std::map<std::string, traffic::ProtectedRoute> held{{"two", {"two","q","dock",2,{3},{},0}}};
    std::vector<std::uint32_t> goals;
    std::vector<traffic::ParkingContinuation> exits;
    std::function<bool(std::uint32_t)> allowed = [](auto v) { return v == 2; };
    const auto plan = [&] {
        routing::Router router(g, 1);
        traffic::GrantWindow window(g, 1);
        return work_point::follow_up_route(job, g, router, window, 0, "one",
            {fleet, held, goals, exits}, allowed);
    };
    SECTION("keep the destination beyond the temporary stop") {
        const auto route = plan();
        REQUIRE(route);
        CHECK(route->nodes == std::vector<std::uint32_t>{0,1,2,3,4});
        CHECK(route->seconds == 16);
        // Появилась встречная заявка. Повторный расчёт до отправки отменяет подъезд.
        allowed = [](auto) { return false; };
        CHECK_FALSE(plan());
    }
    SECTION("another robot needs P as its goal") { goals.push_back(2); CHECK_FALSE(plan()); }
    SECTION("P blocks the last way out of F") { exits.push_back({5,4}); CHECK_FALSE(plan()); }
    SECTION("a third robot already holds the exit") {
        // Резерв действует и до прибытия робота в X.
        fleet.push_back({"third","dock","F",true,true,0.3});
        held.emplace("third", traffic::ProtectedRoute{"third","r","dock",2,{5,1},{2},0});
        CHECK_FALSE(plan());
    }
    SECTION("no reliable snapshot of other routes") { allowed = {}; CHECK_FALSE(plan()); }
    SECTION("confirmed parking at B") { fleet[1].has_mission = false; CHECK_FALSE(plan()); }
    SECTION("reserved final stop at B") { held.at("two").terminal_parking = true; CHECK_FALSE(plan()); }
    SECTION("a clear bypass goes all the way to G") {
        g.edges.push_back({"XY",1,6,10});
        g.edges.push_back({"YG",6,4,10});
        const auto route = plan();
        REQUIRE(route);
        CHECK(route->nodes == std::vector<std::uint32_t>{0,1,6,4});
    }
}

TEST_CASE("A temporary reservation delays departure but can leave a safe approach",
          "[work-point][shared-point-approach][temporary-exit]") {
    // Первый стоит в P. Транзит L → X → R → Z закрывает единственный выезд P → X.
    // Следующий хочет доехать из A в Y. После X первому нужен путь в L.
    constexpr std::uint32_t P = 0, X = 1, L = 2, R = 3, Z = 4, A = 5, Y = 6;
    Graph g;
    g.map_id = "plant";
    g.version = 3;
    g.nodes = {{"P", 0, 4}, {"X", 0, 0}, {"L", -4, 0}, {"R", 4, 0}, {"Z", 8, 0}, {"A", 8, -8}, {"Y", 8, -4}};
    for (std::uint32_t i = 0; i < g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id, i);
    const auto link = [&](auto a, auto b) {
        const auto i = static_cast<std::uint32_t>(g.edges.size());
        g.edges.push_back({std::to_string(i), a, b, 4});
        g.edges.push_back({std::to_string(i + 1), b, a, 4});
        return i;
    };
    const auto px = link(P, X), lx = link(L, X), xr = link(X, R), rz = link(R, Z);
    const auto ay = link(A, Y);
    link(Y, Z);
    routing::Router router(g, 1.0);
    const traffic::GrantWindow window(g, 1.0);
    std::map<std::string, traffic::ProtectedRoute> held{
        {"first", {"first", "first/0/s1", "plant", 3, {P}, {}}},
        {"next",  {"next", "next/0/s0", "plant", 3, {A}, {}}},
        {"pass",  {"pass", "pass/0/s0", "plant", 3, {L, X, R, Z}, {lx, xr, rz}}}};
    std::vector<traffic::TrafficOccupant> fleet{
        {"first", "plant", "P", false, true, 0.3}, {"next", "plant", "A", false, true, 0.3},
        {"pass", "plant", "L", false, true, 0.3}};
    const work_point::NearbyExit nearby{};
    traffic::DetourObservation motion{.fresh = true, .moving_order = traffic::DetourOrder{3, 1},
                                      .confirmed_exit_edges = 2};
    const auto observe = [&](const auto& base) { REQUIRE(base.robot == "pass"); return motion; };
    const auto allowed = [&](std::uint32_t stop) {
        return work_point::approach_keeps_exit(g, router, window, P, "first", {fleet, held, {}, {}},
                                               {"next", stop}, &nearby, observe);
    };
    auto& pass = held.at("pass");
    SECTION("only the approach is allowed until real progress") {
        auto exit = held.at("first");
        exit.nodes = {P, X, L};
        exit.edges = {px, lx + 1};
        auto approach = held.at("next");
        approach.nodes = {A, Y};
        approach.edges = {ay};
        const auto original = held;
        const auto positions = fleet;
        const auto gate = [&](const auto& wanted) {
            const std::array bases{held.at("first"), held.at("next"), pass};
            return traffic::FixedRouteGate{}.check(g, fleet, bases, wanted).granted;
        };
        REQUIRE(gate(approach));
        CHECK(allowed(Y));
        CHECK(held == original);
        CHECK(fleet == positions);
        CHECK_FALSE(gate(exit));
        // Перепроверка после записи команды. Фактический выезд ещё закрыт.
        held.at("next") = approach;
        CHECK(allowed(Y));
        CHECK_FALSE(work_point::departure_with_traffic(g, router, window, P, "first", {fleet, held, {}, {}}));
        pass.reached = 1;
        fleet.back().node = "X";
        CHECK_FALSE(gate(exit));
        pass.reached = 2;
        fleet.back().node = "R";
        fleet.back().pose = traffic::ObservedTrafficPose{4, 0, "pass-s0", 4};
        CHECK(gate(exit));
        motion = {}; // Выезд уже свободен. Прогноз не нужен.
        CHECK(allowed(Y));
    }
    SECTION("the confirmed base ends at the access") {
        motion.confirmed_exit_edges = 1;
        CHECK_FALSE(allowed(Y));
    }
    SECTION("the blocker has stopped") {
        motion.moving_order.reset();
        CHECK_FALSE(allowed(Y));
    }
    SECTION("the last movement is stale") {
        motion.fresh = false;
        CHECK_FALSE(allowed(Y));
    }
    SECTION("the order belongs to another map version") {
        ++motion.moving_order->map_version;
        CHECK_FALSE(allowed(Y));
    }
    SECTION("the access is the final parking place") {
        pass.nodes.resize(2);
        pass.edges.resize(1);
        pass.terminal_parking = true;
        CHECK_FALSE(allowed(Y));
    }
    SECTION("a later return to the access is not confirmed") {
        pass.nodes = {L, X, R, X, L};
        pass.edges = {lx, xr, xr + 1, lx + 1};
        CHECK_FALSE(allowed(Y));
    }
    SECTION("the first robot has not arrived yet") {
        held.erase("first");
        CHECK_FALSE(allowed(Y));
    }
    SECTION("traffic recovery has no complete snapshot") {
        CHECK_FALSE(work_point::approach_keeps_exit(g, router, window, P, "first",
                    {fleet, held, {}, {}}, {"next", Y}, nullptr, observe));
    }
    SECTION("a parked robot or the proposed stop removes the only exit") {
        pass.reached = 1;
        fleet.back().node = "X";
        REQUIRE(allowed(Y));
        CHECK_FALSE(allowed(L));
        CHECK_FALSE(allowed(X));
        CHECK_FALSE(allowed(Z));
        fleet.push_back({"parked", "plant", "L", true, false, 0.3});
        CHECK_FALSE(allowed(Y));
    }
    SECTION("an unrelated reservation still blocks access") {
        held["other"] = {"other", "other/0/s0", "plant", 3, {X}, {}};
        fleet.push_back({"other", "plant", "X", false, true, 0.3});
        CHECK_FALSE(allowed(Y));
    }
    SECTION("unknown footprint or position cannot prove clearance") {
        fleet.back().radius.reset();
        CHECK_FALSE(allowed(Y));
        fleet.back().radius = 0.3;
        fleet.back().node = "unknown";
        CHECK_FALSE(allowed(Y));
    }
    SECTION("the waiting robot overlaps the departure lane") {
        g.nodes[Y].x = -2;
        g.nodes[Y].y = 0.4;
        CHECK_FALSE(allowed(Y));
    }
}

TEST_CASE("Only a confirmed through movement allows a job to wait at its start",
          "[work-point][on-site-start]") {
    using namespace traffic;
    // P — место завершённой поездки. Сосед проходит L → X → R.
    // Для новой поездки P → G нужен X. У второй станции тот же подъезд P.
    constexpr std::uint32_t P=0, X=1, G=2, L=3, R=4, A=5, B=6;
    Graph g;
    g.map_id = "dock";
    g.version = 2;
    g.nodes = {{"P",0,-4},{"X",0,0},{"G",0,4},{"L",-4,0},{"R",4,0},
               {"A",-4,-4.4},{"B",4,-4.4},{"alias",0,-4,{},true,false,{P}}};
    for (std::uint32_t i=0; i<g.nodes.size(); ++i) g.node_index.emplace(g.nodes[i].id,i);
    g.edges = {{"PX",P,X,4},{"XP",X,P,4},{"XG",X,G,4},{"LX",L,X,4},{"XR",X,R,4},{"AB",A,B,8}};
    Mission mine{.id="job",.map_id=g.map_id,.steps={{"P"},{"G"}}};
    Mission other{.id="peer",.map_id=g.map_id,.steps={{"R"}}};
    std::vector<Mission*> active{&mine,&other};
    std::vector<TrafficOccupant> fleet{{"idle",g.map_id,"P",true,false,0.3},
                                       {"lead",g.map_id,"L",false,true,0.3}};
    std::map<std::string,ProtectedRoute> held{{"lead",{"lead","peer/0/s0",g.map_id,2,{L,X,R},{3,4},0,true}}};
    std::vector<TransitPassage> passages{{"lead",3},{"lead",4}};
    DetourObservation motion{.fresh=true,.moving_order=DetourOrder{2,1},.confirmed_exit_edges=2};
    std::vector<ParkingContinuation> exits;
    bool available = true;
    const auto plan = [&](bool may_wait = true) {
        routing::Router router(g,1.);
        GrantWindow window(g,1.);
        const auto goals = work_point::remaining_arrival_nodes(g,active,"idle");
        const work_point::OnSiteWait wait{active,passages,[&](const auto&) { return motion; }};
        return work_point::follow_up_route(mine,g,router,window,P,"idle",{fleet,held,goals,exits},
            [&](auto v) { return v == P && available; }, may_wait ? &wait : nullptr);
    };
    SECTION("same decision for a queued job and before AddMission") {
        CHECK_FALSE(plan(false)); // При обгоне нужен немедленный выезд.
        const auto route = plan();
        REQUIRE(route);
        CHECK(route->nodes == std::vector{P,X,G});
        mine.robot_id = "idle";
        mine.state = "ASSIGNED";
        CHECK(plan());
        const auto saved = held.at("lead");
        CHECK(saved.reached == 0);
        CHECK(saved.nodes == std::vector{L,X,R});
        CHECK(fleet.back().node == "L");
        motion.moving_order.reset();
        CHECK_FALSE(plan());
    }
    SECTION("no matching State") { motion={}; CHECK_FALSE(plan()); }
    SECTION("stale moving State") { motion.fresh=false; CHECK_FALSE(plan()); }
    SECTION("stopped or paused peer") { motion.moving_order.reset(); CHECK_FALSE(plan()); }
    SECTION("another map revision") { motion.moving_order->map_version++; CHECK_FALSE(plan()); }
    SECTION("only the entry is confirmed") { motion.confirmed_exit_edges=1; CHECK_FALSE(plan()); }
    SECTION("inconsistent confirmation") { motion.confirmed_exit_edges=3; CHECK_FALSE(plan()); }
    SECTION("the base ends at the crossing") {
        auto& lead=held.at("lead");
        lead.nodes.pop_back(); lead.edges.pop_back(); passages.pop_back();
        motion.confirmed_exit_edges=1;
        CHECK_FALSE(plan());
    }
    SECTION("the stationary robot has a different task") { fleet[0].has_mission=true; CHECK_FALSE(plan()); }
    SECTION("another claimant is queued") { other.steps={{"P"}}; CHECK_FALSE(plan()); }
    SECTION("a station shares this arrival") { other.steps={{"alias"}}; CHECK_FALSE(plan()); }
    SECTION("current route needs this point") { available=false; CHECK_FALSE(plan()); }
    SECTION("peer will return through the waiting point") { passages.push_back({"lead",1}); CHECK_FALSE(plan()); }
    SECTION("a nearby lane needs the footprint") {
        fleet.push_back({"third",g.map_id,"A",false,true,0.3});
        passages.push_back({"third",5});
        CHECK_FALSE(plan());
    }
    SECTION("another vehicle is already parked beyond X") {
        fleet.push_back({"third",g.map_id,"G",true,false,0.3});
        CHECK_FALSE(plan());
    }
    SECTION("a pickup or handoff must not use this exception") {
        mine.steps[1].actions.push_back({{"actionType","pick"}});
        CHECK_FALSE(plan());
    }
    SECTION("a requested robot cannot be replaced") { mine.requested_robot_id="other"; CHECK_FALSE(plan()); }
    SECTION("a through movement needs an unambiguous trace") { passages.clear(); CHECK_FALSE(plan()); }
    SECTION("the first physical node is a junction") {
        g.edges.push_back({"AP",A,P,4});
        g.edges.push_back({"PB",P,B,4});
        CHECK_FALSE(plan());
    }
}
