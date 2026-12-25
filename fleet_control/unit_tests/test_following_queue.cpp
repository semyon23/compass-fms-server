#include "missions/FollowingQueue.hpp"
#include "missions/FollowingReview.hpp"
#include "missions/FollowingRelease.hpp"
#include "traffic/TrafficDecision.hpp"
#include "traffic/BaseBoundary.hpp"
#include "unit_tests/ReplayScene.hpp"
#include "fms_types.pb.h"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <google/protobuf/util/time_util.h>
#include <set>

namespace {
using namespace traffic;
using State = FollowingQueue::State;
using Direction = FollowingQueue::Direction;
using namespace fms::v1;

// R → X → Y → Z. Ведущий L прошёл X → Y и ждёт робота T в Z.
// У T уже есть выезд Z → D. Его нет среди заявок на продление.
struct Scene {
    Graph graph{.map_id = "road", .version = 1};
    std::vector<TrafficOccupant> fleet;
    std::vector<ProtectedRoute> held;
    std::map<std::string, ProtectedRoute> paths;
    std::map<std::string, RobotStatus> robots;
    std::map<std::string, MoveProgress> moves;
    std::map<std::string, std::size_t> steps;
    std::set<std::string> sending;
    std::string instance = "stream";
    std::int64_t now = 100000;

    void observe(const ProtectedRoute& base, const ProtectedRoute& plan, bool driving) {
        const auto& id = base.robot;
        const auto node = graph.nodes.at(base.nodes.at(base.reached));
        paths[id] = plan;
        auto& s = robots[id];
        s.set_robot_id(id);
        s.set_mission_id(base.key.substr(0, base.key.find('/')));
        s.set_last_node_id(node.id);
        s.set_localized(true);
        s.mutable_pose()->set_map_id(graph.map_id);
        s.mutable_pose()->set_x(node.x);
        s.mutable_pose()->set_y(node.y);
        s.set_connection(CONNECTION_STATE_ONLINE);
        s.set_driving(driving);
        s.set_operating_mode(OPERATING_MODE_AUTOMATIC);
        s.mutable_safety()->set_emergency_stop(EMERGENCY_STOP_NONE);
        *s.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(now);
        s.mutable_observed_order()->set_node_sequence(2 * base.reached);
        s.mutable_observed_order()->set_order_id(s.mission_id() + "-s0");
        auto& p = moves[id];
        p.set_last_node_id(node.id);
        p.set_last_node_index(base.reached);
        p.set_released_nodes(base.nodes.size());
        p.set_total_nodes(plan.nodes.size());
        p.set_waiting_for_release(!driving && base.nodes.size() < plan.nodes.size());
    }

    auto inspect(const ProtectedRoute& wanted) {
        const auto read = [&](const TrafficOccupant& owner, const ProtectedRoute* base) {
            const auto& s = robots.at(owner.robot);
            FollowingQueue::Peer peer{&s};
            if (base) {
                peer.step.emplace(TrafficChanges::Step{instance, owner.robot, s.mission_id(), steps[owner.robot], 1,
                                                      moves.at(owner.robot), sending.contains(owner.robot)});
                if (paths.contains(owner.robot)) peer.plan = paths.at(owner.robot);
            }
            return peer;
        };
        return FollowingQueue{graph, fleet, held, "stream", now, read}.inspect(wanted);
    }
};

struct Road : Scene {
    Road() {
        graph.nodes = {{"R", 0, 0}, {"X", 2, 0}, {"Y", 4, 0}, {"Z", 6, 0}, {"D", 6, 2}, {"P", 8, 0}};
        graph.edges = {{"RX", 0, 1, 2}, {"XY", 1, 2, 2}, {"YZ", 2, 3, 2}, {"ZD", 3, 4, 2}, {"ZP", 3, 5, 2}};
        for (auto i = 0u; i < graph.nodes.size(); ++i) graph.node_index[graph.nodes[i].id] = i;
        for (auto i = 0u; i < graph.edges.size(); ++i) graph.edge_index[graph.edges[i].id] = i;
        fleet = {{"R", "road", "R", false, true}, {"L", "road", "Y", false, true}, {"T", "road", "Z", false, true}};
        held = {{"R", "rear/0/s0", "road", 1, {0}, {}, 0}, {"L", "lead/0/s0", "road", 1, {1, 2}, {1}, 1},
                {"T", "cross/0/s0", "road", 1, {3, 4}, {3}, 0}};
        observe(held[0], {"R", "rear/0/s0", "road", 1, {0, 1, 2, 3, 5}, {0, 1, 2, 4}, 0}, false);
        observe(held[1], {"L", "lead/0/s0", "road", 1, {1, 2, 3, 5}, {1, 2, 4}, 1}, false);
        observe(held[2], held[2], true);
    }
    auto queue() { return inspect(paths.at("R")); }
};

TEST_CASE("A waiting leader depends on a crossing vehicle with an issued exit", "[following-queue]") {
    Road road;
    const auto held = road.held;
    const auto q = road.queue();
    REQUIRE(q.size() == 2);
    CHECK(q[0].robot == "L");
    CHECK(q[0].target == "Y");
    CHECK(q[0].direction == Direction::Same);
    CHECK(q[0].state == State::WaitingBase);
    CHECK(q[0].recheck_at.empty());
    CHECK(q[1].robot == "T");
    CHECK(q[1].direction == Direction::Other);
    CHECK(q[1].state == State::Moving);
    CHECK(q[1].recheck_at == "D");
    CHECK(road.held == held);
}

// Номер строки control, сообщение MQTT и проход сохранены в данных.
// Не берём подтверждение из следующего прохода.
struct Frame : Scene {
    ProtectedRoute wanted;
    explicit Frame(const std::string& name, const nlohmann::json* extra = nullptr) {
        const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_queue.json";
        static const auto data = nlohmann::json::parse(std::ifstream(file));
        const auto& row = extra ? *extra : data.at("cases").at(name);
        graph = replay::read_map(data.at("maps").at(row.at("map").get<std::string>()));
        row.at("wanted").get_to(wanted);
        row.at("held").get_to(held);
        row.at("occupants").get_to(fleet);
        row.at("at").get_to(now);
        for (const auto& peer : row.at("peers")) {
            const auto id = peer.at("robot").get<std::string>();
            const auto entry = std::ranges::find(held, id, &ProtectedRoute::robot);
            REQUIRE(entry != held.end());
            const auto& base = *entry;
            const auto& state = peer.at("state");
            const auto& pos = peer.at("position");
            observe(base, base, state.at("driving").get<bool>());
            if (peer.contains("plan")) peer.at("plan").get_to(paths.at(id));
            else paths.erase(id);
            peer.at("step").get_to(steps[id]);
            auto& s = robots.at(id);
            s.set_last_node_id(state.at("node").get<std::string>());
            s.mutable_pose()->set_x(pos.at("x").get<double>());
            s.mutable_pose()->set_y(pos.at("y").get<double>());
            s.mutable_observed_order()->set_node_sequence(state.at("sequence").get<unsigned>());
            s.mutable_observed_order()->set_update_id(state.at("update").get<unsigned>());
            s.mutable_observed_order()->set_order_id(state.at("order").get<std::string>());
            *s.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(
                now - peer.at("age").get<std::int64_t>());
            const auto& event = peer.at("move");
            auto& p = moves.at(id);
            p.set_last_node_id(event.at("node").get<std::string>());
            p.set_last_node_index(event.at("index").get<unsigned>());
            p.set_total_nodes(peer.at("total").get<unsigned>());
            p.set_released_nodes(event.at("released").get<unsigned>());
            p.set_revision(event.at("revision").get<unsigned>());
            p.set_confirmed_revision(event.at("confirmed").get<unsigned>());
            p.set_waiting_for_release(event.at("waiting").get<bool>());
            p.set_base_requested(event.at("base_request").get<bool>());
        }
    }
    auto queue() { return inspect(wanted); }
};

TEST_CASE("B25 sees the same queue before and after the detour opens", "[following-queue][following-b25]") {
    for (const auto* name : {"B25-691", "B25-692"}) {
        CAPTURE(name);
        Frame scene(name);
        const auto q = scene.queue();
        REQUIRE(q.size() == 2);
        CHECK(q[0].robot == "amr-06");
        CHECK(q[0].target == "n080");
        CHECK(q[0].direction == Direction::Same);
        CHECK(q[0].state == State::WaitingBase);
        CHECK(q[0].recheck_at.empty());
        CHECK(q[1].robot == "amr-03");
        CHECK(q[1].target == "n081");
        CHECK(q[1].direction == Direction::Other);
        CHECK(q[1].state == State::Moving);
        CHECK(q[1].recheck_at == "n062");
        const nlohmann::json trace = q;
        CHECK(trace.at(0).at("direction") == "same");
        CHECK(trace.at(0).at("state") == "waiting_base");
        CHECK(trace.at(1).at("recheck_at") == "n062");
    }
    Frame second("B25-1006");
    const auto q = second.queue();
    REQUIRE(q.size() == 1);
    CHECK(q.front().direction == Direction::Other);
    CHECK(q.front().robot == "amr-03");
    CHECK(q.front().target == "n012");
}

TEST_CASE("A moving leader and a delayed State are different observations", "[following-queue][following-small]") {
    Frame before("small-199");
    const auto q = before.queue();
    REQUIRE(q.size() == 1);
    CHECK(q.front().state == State::Moving);
    CHECK(q.front().direction == Direction::Same);
    CHECK(q.front().target == "n048");
    CHECK(q.front().recheck_at == "n083");

    Frame split("small-200");
    const auto stale = split.queue();
    REQUIRE(stale.size() == 1);
    CHECK(stale.front().state == State::OutOfSync);
    CHECK(stale.front().direction == Direction::Unknown);
    CHECK(stale.front().recheck_at.empty());
    const nlohmann::json trace = stale;
    CHECK(trace.at(0).at("state") == "out_of_sync");
    CHECK(trace.at(0).at("occupied") == "n048");
    CHECK(trace.at(0).at("progress") == "n083");
}

TEST_CASE("A new State alone cannot advance the reservation", "[following-queue][following-small]") {
    Frame scene("small-199");
    // Меняем порядок двух реальных сообщений из проходов 200 и 201.
    // State уже получен, прогресс и резерв пока на n048.
    auto& owner = scene.fleet.at(0);
    REQUIRE(owner.robot == "amr-01");
    auto& s = scene.robots.at(owner.robot);
    const auto& position = scene.graph.nodes.at(scene.graph.find_node("n083").value());
    s.set_last_node_id(position.id);
    s.mutable_observed_order()->set_node_sequence(6);
    s.mutable_pose()->set_x(position.x);
    s.mutable_pose()->set_y(position.y);
    owner.node = position.id;
    owner.pose = ObservedTrafficPose{position.x, position.y, "lead-s0", 6};
    const auto pending = scene.queue();
    REQUIRE(pending.size() == 1);
    CHECK(pending.front().state == State::OutOfSync);
    CHECK(pending.front().adjacent_update);
    CHECK(pending.front().recheck_at.empty());
    CHECK(scene.held.at(0).reached == 2);

    scene.moves.at(owner.robot).set_last_node_index(3);
    scene.moves.at(owner.robot).set_last_node_id(position.id);
    scene.held.at(0).reached = 3;
    const auto synced = scene.queue();
    REQUIRE(synced.size() == 1);
    CHECK(synced.front().state == State::Moving);
    CHECK(synced.front().target == "n083");
    CHECK(synced.front().recheck_at == "n049");
}

TEST_CASE("A stop has a cause only if the observation confirms it", "[following-queue]") {
    Road road;
    auto& s = road.robots.at("L");
    auto& move = road.moves.at("L");
    State expected = State::Unknown;
    SECTION("pausing is explicit") { s.set_paused(true); expected = State::Paused; }
    SECTION("safety field is occupied") {
        s.mutable_safety()->set_field_violation(true);
        expected = State::FieldStop;
    }
    SECTION("critical error") {
        s.add_errors()->set_level(ERROR_LEVEL_CRITICAL);
        expected = State::Fault;
    }
    SECTION("offline does not mean idle") { s.set_connection(CONNECTION_STATE_OFFLINE); }
    SECTION("unconfirmed update") { move.set_revision(1); expected = State::Pending; }
    SECTION("being sent") { road.sending.insert("L"); expected = State::Pending; }
    SECTION("stale State") { road.now += DetourTiming::state_interval + 1; }
    SECTION("no matching observation for a physical footprint") {
        road.fleet[1].radius = .5;
        expected = State::OutOfSync;
    }
    SECTION("old stream") { road.instance = "before"; expected = State::OutOfSync; }
    SECTION("old order on same node") {
        s.mutable_observed_order()->set_order_id("older-s0");
        expected = State::OutOfSync;
    }
    SECTION("same node at another sequence") {
        s.mutable_observed_order()->set_node_sequence(12);
        expected = State::OutOfSync;
    }
    SECTION("stopped with issued base and no known cause") {
        road.robots.at("T").set_driving(false);
        const auto q = road.queue();
        REQUIRE(q.size() == 2);
        CHECK(q.back().state == State::Stopped);
        CHECK(q.back().recheck_at.empty());
        return;
    }
    SECTION("idle robot has neither an order in progress nor a mission") {
        road.held.erase(road.held.begin() + 1);
        road.fleet[1].stationary = true;
        road.fleet[1].has_mission = false;
        s.set_mission_id("");
        s.mutable_observed_order()->set_idle(true);
        expected = State::Idle;
    }
    const auto q = road.queue();
    REQUIRE(q.size() == 1);
    CHECK(q.front().state == expected);
    CHECK(q.front().direction == Direction::Unknown);
    CHECK(q.front().recheck_at.empty());
}

TEST_CASE("Only a shared directed approach establishes following", "[following-queue]") {
    Road road;
    auto& base = road.held[1];
    auto& path = road.paths.at("L");
    SECTION("a parallel lane is not the same lane") {
        road.graph.edges.push_back({"XY2",1,2,2});
        base.edges[0] = path.edges[0] = 5;
    }
    SECTION("a return along the approach is a conflict") {
        road.graph.edges.push_back({"YX",2,1,2});
        path.nodes = {1,2,1};
        path.edges = {1,5};
        road.moves.at("L").set_total_nodes(3);
    }
    SECTION("no matching route after a step change") {
        path.key = "lead/0/s1";
        const auto q = road.queue();
        REQUIRE(q.size() == 1);
        CHECK(q.front().state == State::OutOfSync);
        return;
    }
    const auto q = road.queue();
    REQUIRE(q.size() == 1);
    CHECK(q.front().direction == Direction::Other);
}

TEST_CASE("The queue ends on a cycle and does not change any grant", "[following-queue]") {
    Road road;
    road.graph.edges.push_back({"YR",2,0,4});
    auto& path = road.paths.at("L");
    path.nodes = {1,2,0};
    path.edges = {1,5};
    road.moves.at("L").set_total_nodes(3);
    const auto q = road.queue();
    REQUIRE(q.size() == 2);
    CHECK(q.back().robot == "R");
    CHECK(q.back().state == State::Cycle);
    CHECK(road.held.front().nodes.size() == 1);
}

TEST_CASE("A moving robot can still have no clear exit", "[following-queue]") {
    Road road;
    // Выезд T в D оканчивается рядом с Z. Корпус по-прежнему перекрывает проезд.
    road.graph.nodes[4].y = .6;
    for (auto& owner : road.fleet) {
        owner.radius = .5;
        const auto& s = road.robots.at(owner.robot);
        owner.pose = ObservedTrafficPose{s.pose().x(), s.pose().y(), s.observed_order().order_id(),
                                         s.observed_order().node_sequence()};
    }
    const auto q = road.queue();
    REQUIRE(q.size() == 2);
    CHECK(q.back().state == State::Moving);
    CHECK(q.back().recheck_at.empty());
}

TEST_CASE("Following uses all dependent robots up to the moving leader", "[following-queue]") {
    Scene scene;
    constexpr unsigned last = 12;
    auto& graph = scene.graph;
    for (unsigned i = 0; i <= last + 1; ++i) {
        const auto node = "N" + std::to_string(i);
        graph.node_index[node] = i;
        graph.nodes.push_back({node, 2. * i, 0});
        if (i) {
            const auto edge = "E" + std::to_string(i);
            graph.edge_index[edge] = i - 1;
            graph.edges.push_back({edge, i - 1, i, 2});
        }
    }
    for (unsigned i = 0; i <= last; ++i) {
        const auto robot = "R" + std::to_string(i);
        scene.fleet.push_back({robot, graph.map_id, graph.nodes[i].id, false, true});
        ProtectedRoute base{robot, robot + "/0/s0", graph.map_id, 1, {i}, {}, 0};
        if (i) {
            base.nodes.insert(base.nodes.begin(), i - 1);
            base.edges.push_back(i - 1);
            base.reached = 1;
        }
        auto path = base;
        path.nodes.push_back(i + 1);
        path.edges.push_back(i);
        if (i == last) base = path;
        scene.held.push_back(base);
        scene.observe(base, path, i == last);
    }
    const auto q = scene.inspect(scene.paths.at("R0"));
    REQUIRE(q.size() == last);
    for (unsigned i = 0; i < last; ++i) {
        CHECK(q[i].robot == "R" + std::to_string(i + 1));
        CHECK(q[i].direction == Direction::Same);
        CHECK(q[i].state == (i + 1 == last ? State::Moving : State::WaitingBase));
    }
    CHECK(q.back().recheck_at == "N13");
}

TEST_CASE("Two consecutive snapshots move the observation point after a confirmed exit",
          "[following-queue][following-small]") {
    // Малый стенд, два прохода после снятия паузы. Не подменяем ими данные прохода 200.
    Frame before("resumed-216");
    Frame after("resumed-217");
    const auto first = before.queue();
    const auto second = after.queue();
    REQUIRE(first.size() == 1);
    REQUIRE(second.size() == 1);
    CHECK(first[0].state == State::Moving);
    CHECK(second[0].state == State::Moving);
    CHECK(first[0].direction == Direction::Same);
    CHECK(second[0].direction == Direction::Same);
    CHECK(first[0].target == "n048");
    CHECK(first[0].recheck_at == "n083");
    CHECK(second[0].target == "n083");
    CHECK(second[0].recheck_at == "n049");
}

using namespace std::chrono_literals;
using Review = FollowingReview;
using Action = Review::Action;

struct Offer : Frame {
    GrantWindow window{graph, 1.};
    std::vector<FollowingQueue::Link> chain = queue();
    routing::Route via;
    Review::Tick now{100s};
    std::optional<Review::Tick> deadline;

    explicit Offer(const std::string& name) : Frame(name) {
        const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_detours.json";
        static const auto data = nlohmann::json::parse(std::ifstream(file));
        const auto& detour = data.at(name).at("gate").at("detour");
        detour.at("nodes").get_to(via.nodes);
        detour.at("edges").get_to(via.edges);
        detour.at("seconds").get_to(via.seconds);
    }

    auto compare(Review& review, bool safe_here = true, bool safe_approach = false) const {
        return review.choose({graph, window, wanted, via, chain, now, deadline, safe_here, safe_approach});
    }
};

TEST_CASE("B25 holds the costly turn only once and keeps the later shortcut", "[following-choice][following-b25]") {
    Offer scene("B25-692");
    Review review;
    REQUIRE(scene.chain.size() == 2);
    REQUIRE_FALSE(scene.window.is_junction(scene.wanted.nodes.at(scene.wanted.reached)));
    REQUIRE(scene.window.is_junction(scene.wanted.nodes[scene.wanted.reached + 1]));
    // Открылся объезд. Прежние 35,6 с на точке не означают, что его уже сравнивали.
    const auto first = scene.compare(review);
    REQUIRE(first.action == Action::Wait);
    CHECK(first.peer == "amr-03");
    CHECK(first.until == scene.now + 10s);
    CHECK(first.direct_ms >= 20'720);
    CHECK(first.direct_ms < 20'730);
    CHECK(first.detour_ms >= 88'905);
    CHECK(first.detour_ms < 88'930);
    scene.now += 3s;
    CHECK(scene.compare(review).until == first.until);
    scene.now = first.until;
    CHECK(scene.compare(review).action == Action::Detour);
    scene.now += 5s;
    CHECK(scene.compare(review).action == Action::Detour);

    Offer shortcut("B25-1006");
    const auto second = shortcut.compare(review);
    CHECK(second.action == Action::Detour);
    CHECK(second.detour_ms < second.direct_ms);
}

TEST_CASE("A split report can only postpone a detour for one second", "[following-choice][following-small]") {
    Offer scene("small-200");
    Review review;
    REQUIRE(scene.chain.size() == 1);
    REQUIRE(scene.chain.front().adjacent_update);
    REQUIRE_FALSE(scene.window.is_junction(scene.wanted.nodes.at(scene.wanted.reached)));
    const auto first = scene.compare(review, true, true);
    REQUIRE(first.action == Action::Sync);
    CHECK(first.peer == "amr-01");
    CHECK(first.until == scene.now + 1s);
    scene.now += 750ms;
    CHECK(scene.compare(review).until == first.until);
    scene.now = first.until;
    CHECK(scene.compare(review).action == Action::Detour);
    scene.now += 750ms;
    CHECK(scene.compare(review).action == Action::Detour);

    SECTION("A new order cannot justify another delay") {
        auto& s = scene.robots.at("amr-01");
        s.mutable_observed_order()->set_order_id("other-s0");
        scene.fleet.at(0).pose->order = "other-s0";
        scene.chain = scene.queue();
        REQUIRE_FALSE(scene.chain.front().adjacent_update);
        Review other;
        CHECK(scene.compare(other).action == Action::Detour);
    }
    SECTION("An earlier deadline also bounds synchronization") {
        scene.deadline = scene.now + 230ms;
        Review other;
        CHECK(scene.compare(other).until == *scene.deadline);
        CHECK(scene.compare(other, false, true).action == Action::Detour);
    }
    SECTION("A change of revision is not a change of position") {
        scene.robots.at("amr-01").mutable_observed_order()->set_update_id(9);
        REQUIRE_FALSE(scene.queue().at(0).adjacent_update);
    }
}

TEST_CASE("A queue keeps its original deadline across a handover", "[following-choice][following-b25]") {
    Offer scene("B25-692");
    Review review;
    scene.deadline = scene.now + 4s;
    const auto start = scene.compare(review, true, true);
    REQUIRE(start.action == Action::Wait);
    CHECK(start.until == *scene.deadline);
    scene.deadline.reset();
    scene.now += 2s;
    scene.chain.pop_back();
    Review no_history;
    CHECK(scene.compare(no_history).action == Action::Detour);
    const auto gap = scene.compare(review);
    REQUIRE(gap.action == Action::Sync);
    CHECK(gap.until == scene.now + 1s);
    scene.now += 400ms;
    scene.chain[0].state = State::Pending;
    CHECK(scene.compare(review).until == gap.until);
    scene.chain[0].state = State::Moving;
    scene.chain[0].recheck_at = "n081";
    const auto moving = scene.compare(review);
    CHECK(moving.action == Action::Wait);
    CHECK(moving.until == start.until);
    scene.now = start.until;
    CHECK(scene.compare(review).action == Action::Detour);
}

TEST_CASE("A confirmed exit and a legal stop are both necessary", "[following-choice][following-b25]") {
    Offer scene("B25-692");
    Review review;
    CHECK(scene.compare(review, false, true).action == Action::Detour);
    REQUIRE(scene.compare(review).action == Action::Wait);
    for (auto state : {State::Paused, State::Stopped, State::Idle, State::Unknown, State::Fault,
                       State::OutOfSync, State::FieldStop, State::Cycle, State::Pending}) {
        scene.chain.back().state = state;
        CHECK(scene.compare(review).action == Action::Detour);
    }
    scene.chain.back().state = State::Moving;
    scene.chain[0].direction = Direction::Other;
    CHECK(scene.compare(review).action == Action::Detour);
    scene.chain[0].direction = Direction::Same;
    scene.chain.back().recheck_at.clear();
    CHECK(scene.compare(review).action == Action::Detour);
}

TEST_CASE("Only a free common edge can move the stop without renewing the budget", "[following-choice]") {
    Road road;
    // Сначала проверяем запрет остановки на самой развилке X.
    // Потом добавляем точку перед ней. На Y стоит L.
    road.graph.edges.push_back({"XP", 1, 5, 9});
    road.graph.nodes.push_back({"S", -2, 0});
    road.graph.edges.push_back({"SR", 6, 0, 2});
    const GrantWindow window(road.graph, 1.);
    REQUIRE(window.is_junction(1));
    REQUIRE_FALSE(window.is_junction(0));
    routing::Route via;
    via.nodes = {0, 1, 5};
    via.edges = {0, 5};
    auto path = road.paths.at("R");
    auto chain = road.queue();
    REQUIRE(chain.front().free_edges == 1);
    Review r;
    Review::Tick t{10s};
    auto choose = [&](bool here, bool forward) {
        return r.choose({road.graph, window, path, via, chain, t, {}, here, forward});
    };
    CHECK(choose(false, true).action == Action::Detour);
    path.nodes.insert(path.nodes.begin(), 6);
    path.edges.insert(path.edges.begin(), 6);
    via.nodes.insert(via.nodes.begin(), 6);
    via.edges.insert(via.edges.begin(), 6);
    chain.front().free_edges = 2;
    const auto parked = choose(true, false);
    REQUIRE(parked.action == Action::Wait);
    CHECK(parked.until == t + 3s);
    CHECK(choose(false, false).action == Action::Detour);
    const auto go = choose(false, true);
    CHECK(go.action == Action::Approach);
    CHECK(go.until == parked.until);
    chain.front().free_edges = 0;
    CHECK(choose(true, true).action == Action::Wait);
    t += 2s;
    path.reached = 1;
    via.nodes.erase(via.nodes.begin());
    via.edges.erase(via.edges.begin());
    CHECK(choose(true, true).until == parked.until);
    t += 1s;
    CHECK(choose(true, true).action == Action::Detour);
    // Другая попытка миссии получает собственный срок.
    path.key = "retry/1/s0";
    CHECK(choose(true, true).until == t + 3s);
    via.edges = {0, 1, 2, 4};
    via.nodes = {0, 1, 2, 3, 5};
    CHECK(choose(true, true).action == Action::Detour);
    via.nodes.back() = 4;
    CHECK(choose(true, true).action == Action::Detour);
    via.nodes.clear();
    CHECK(choose(true, true).action == Action::Detour);
}

TEST_CASE("A following approach still checks the current reservation and footprint", "[following-choice]") {
    Road road;
    const auto& path = road.paths.at("R");
    const auto bases = road.held;
    const auto prefix = Review::approach(road.graph, road.fleet, road.held, path);
    REQUIRE(prefix.granted);
    CHECK(prefix.released_nodes == 2);
    CHECK_FALSE(prefix.detour);
    CHECK(road.held == bases);
    road.fleet.push_back({"parked", "road", "X", true, false});
    const auto occupied = Review::approach(road.graph, road.fleet, road.held, path);
    CHECK_FALSE(occupied.granted);
    road.fleet.back().node = "D";
    road.fleet.back().radius = 5.;
    road.fleet.front().radius = 0.3;
    CHECK_FALSE(Review::approach(road.graph, road.fleet, road.held, path).granted);
    CHECK(road.held == bases);
}

TEST_CASE("Following never starts a new timer after the original decision expires", "[following-choice]") {
    Offer scene("B25-692");
    Review review;
    scene.deadline = scene.now - 1ms;
    CHECK(scene.compare(review).action == Action::Detour);
    scene.deadline.reset();
    CHECK(review.expired(scene.wanted, scene.now));
    CHECK(scene.compare(review).action == Action::Detour);
    auto next = scene.wanted;
    next.key = "next/0/s1";
    CHECK_FALSE(review.expired(next, scene.now));
    next = scene.wanted;
    ++next.version;
    CHECK_FALSE(review.expired(next, scene.now));
}

TEST_CASE("An unconfirmed update cannot turn a stopped leader into a moving one", "[following-choice][following-small]") {
    Offer scene("small-200");
    Review review;
    auto& robot = scene.robots.at("amr-01");
    robot.set_driving(false);
    scene.chain = scene.queue();
    REQUIRE_FALSE(scene.chain.empty());
    CHECK_FALSE(scene.chain.front().adjacent_update);
    CHECK(scene.compare(review).action == Action::Detour);
    robot.set_driving(true);
    scene.instance = "other-stream";
    scene.chain = scene.queue();
    CHECK_FALSE(scene.chain.front().adjacent_update);
    CHECK(scene.compare(review).action == Action::Detour);
}

const nlohmann::json& release_data(const std::string& name) {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_release.json";
    static const auto data = nlohmann::json::parse(std::ifstream(file));
    return data.at(name);
}

// В B25 к этому моменту №4 уже получила объезд. Проверяем вариант,
// в котором №4 сохранила прежнюю base у n030. Остальной парк берём из журнала.
void next_leader_frame(Offer& scene, const std::string& name) {
    const auto& row = release_data(name);
    const auto& state = row.at("control_state");
    const auto self = *std::ranges::find(scene.held, scene.wanted.robot, &ProtectedRoute::robot);
    const auto position = *std::ranges::find(scene.fleet, scene.wanted.robot, &TrafficOccupant::robot);
    row.at("held").get_to(scene.held);
    row.at("occupants").get_to(scene.fleet);
    scene.held.push_back(self);
    scene.fleet.push_back(position);
    const auto id = state.at("robot").get<std::string>();
    const auto& leader = *std::ranges::find(scene.held, id, &ProtectedRoute::robot);
    const auto& owner = *std::ranges::find(scene.fleet, id, &TrafficOccupant::robot);
    auto& robot = scene.robots.at(id);
    robot.set_driving(state.at("driving").get<bool>());
    robot.set_last_node_id(owner.node);
    robot.mutable_pose()->set_x(owner.pose->x);
    robot.mutable_pose()->set_y(owner.pose->y);
    robot.mutable_observed_order()->set_node_sequence(owner.pose->sequence);
    robot.mutable_observed_order()->set_update_id(state.at("update").get<unsigned>());
    auto& p = scene.moves.at(id);
    p.set_last_node_id(owner.node);
    p.set_last_node_index(leader.reached);
    p.set_waiting_for_release(false);
    p.set_base_requested(false);
    p.set_released_nodes(leader.nodes.size());
    p.set_revision(robot.observed_order().update_id());
    p.set_confirmed_revision(p.revision());
    const auto time = row.at("at_ms").get<std::int64_t>();
    scene.now += std::chrono::milliseconds(time - scene.Scene::now);
    scene.Scene::now = time;
    *robot.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(time);
    scene.chain = scene.queue();
    REQUIRE_FALSE(scene.chain.empty());
}

GateResult released_part(const Frame& scene, const GrantWindow& window, const FollowingQueue::Link& head,
                         bool can_stop = true, std::optional<std::size_t> opposite = {}) {
    return FollowingRelease{scene.graph, window, scene.fleet, scene.held, scene.wanted, head}.propose(
        [&](auto) { return can_stop; }, [&](auto edge) { return edge == opposite; });
}

TEST_CASE("B25 releases the exit only after the leader physically clears the junction",
          "[following-release][following-b25]") {
    Offer scene("B25-692");
    Review review;
    const auto hold = scene.compare(review);
    REQUIRE(hold.action == Action::Wait);
    CHECK_FALSE(released_part(scene, scene.window, scene.chain.front()).granted);
    next_leader_frame(scene, "B25-712");
    REQUIRE(scene.chain.front().state == State::Stopped);
    CHECK_FALSE(released_part(scene, scene.window, scene.chain.front()).granted);
    CHECK(scene.compare(review).action == Action::Sync);
    next_leader_frame(scene, "B25-715");
    REQUIRE(scene.chain.front().state == State::Moving);
    CHECK_FALSE(released_part(scene, scene.window, scene.chain.front()).granted);
    CHECK(scene.compare(review).until == hold.until);
    next_leader_frame(scene, "B25-736");
    const auto& head = scene.chain.front();
    REQUIRE(head.occupied == "n081");
    REQUIRE(head.free_edges == 2);
    const auto base = scene.held;
    const auto advance = released_part(scene, scene.window, head);
    REQUIRE(advance.granted);
    CHECK(advance.released_nodes == scene.wanted.reached + 3);
    CHECK(scene.graph.nodes[scene.wanted.nodes[advance.released_nodes - 1]].id == "n080");
    CHECK_FALSE(advance.detour);
    const auto& path = scene.wanted;
    const auto advanced = advance.released_nodes - path.reached - 1;
    const auto next = review.choose({scene.graph, scene.window, path, scene.via, scene.chain,
                                      scene.now, {}, true, true, advanced});
    REQUIRE(next.action == Action::Approach);
    CHECK(next.edges == 2);
    CHECK(next.until == hold.until);
    CHECK(scene.now - Review::Tick{100s} == 5500ms);
    const auto nodes = std::span(path.nodes).subspan(path.reached);
    const auto edges = std::span(path.edges).subspan(path.reached);
    BoundaryRequest req{.issued=nodes.first(1), .path={nodes,edges,0}, .clear=next.edges,
        .order={.at_entry=true}, .waiting_for_release=true, .at_boundary=true};
    const auto boundary = choose_boundary(scene.window, req, {
        .can_wait=[](auto) { return false; }, .parking=[](auto) { return true; },
        .opposing=[](auto) { return false; }, .following=[](auto i) { return i == 2; }});
    CHECK(boundary.edges == next.edges);
    CHECK(scene.held == base);
    CHECK_FALSE(released_part(scene, scene.window, head, false).granted);
    for (auto i : {0, 1, 2})
        CHECK_FALSE(released_part(scene, scene.window, head, true, scene.wanted.reached + i).granted);
}

TEST_CASE("A split report can postpone the offered replacement selected by the planner",
          "[following-release][following-small]") {
    Offer scene("small-200");
    const auto& record = release_data("small-200").at("continuation");
    REQUIRE(record.at("applied").get<bool>());
    REQUIRE(record.at("action") == "replace_tail");
    REQUIRE(record.at("passage").at("options").at(0).at("result") == "unknown_exit");
    REQUIRE(record.at("passage").at("selected") == 1);
    RouteContinuation turn;
    turn.action = RouteContinuation::Action::ReplaceTail;
    turn.shortcut = scene.via;
    turn.offered_edges = scene.via.edges;
    turn.edges = record.at("edges").get<std::size_t>();
    turn.passage.emplace();
    turn.passage->selected = 1;
    auto& choices = turn.passage->options;
    choices.resize(2);
    choices[0].result = PassageOption::Result::UnknownExit;
    choices[0].blocker = "amr-01";
    choices[1].result = PassageOption::Result::Drive;
    const auto& head = scene.chain.front();
    ContinuationPlanner::Routes routes;
    for (const auto& r : scene.held) routes.emplace(r.robot, r);
    const auto& base = routes.at(scene.wanted.robot);
    TimedDetourPlanner timed{scene.graph, 1.};
    DetourTiming timing{timed, {}, scene.now, nullptr, [](auto) { return false; }};
    ContinuationPlanner planner({base, scene.wanted, routes, timing, true, true, false, false});
    GateResult gate{.granted=true, .released_nodes=base.nodes.size()+scene.via.edges.size(), .detour=scene.via};
    REQUIRE(planner.review(gate, false, [&](auto, const auto*) { return turn; }));
    REQUIRE(planner.applied());
    REQUIRE(gate.detour);
    REQUIRE(FollowingRelease::can_sync(planner.choice(), *gate.detour, head));
    Review review;
    const auto gap = scene.compare(review);
    REQUIRE(gap.action == Action::Sync);
    CHECK(gap.until == scene.now + 1s);
    scene.now = gap.until;
    CHECK(scene.compare(review).action == Action::Detour);
    CHECK_FALSE(released_part(scene, scene.window, head).granted);
    choices.front().delayed.insert("other");
    CHECK_FALSE(FollowingRelease::can_sync(turn, scene.via, head));
    choices.front().delayed.clear();
    choices.front().result = PassageOption::Result::PriorGrant;
    CHECK_FALSE(FollowingRelease::can_sync(turn, scene.via, head));
    choices.front().result = PassageOption::Result::UnknownExit;
    turn.offered_edges.clear();
    CHECK_FALSE(FollowingRelease::can_sync(turn, scene.via, head));
}

TEST_CASE("A new base acknowledgement at rest only bridges the existing wait",
          "[following-release][following-b25]") {
    Offer scene("B25-692");
    Review review;
    const auto start = scene.compare(review);
    REQUIRE(start.action == Action::Wait);
    next_leader_frame(scene, "B25-712");
    REQUIRE(scene.chain.size() == 1);
    auto& head = scene.chain.front();
    REQUIRE(head.has_exit);
    const auto initial = head;
    Review fresh;
    CHECK(scene.compare(fresh).action == Action::Detour);
    for (auto state : {State::Paused, State::Fault, State::FieldStop, State::Idle}) {
        head.state = state;
        CHECK(scene.compare(review).action == Action::Detour);
    }
    head = initial;
    head.has_exit = false;
    CHECK(scene.compare(review).action == Action::Detour);
    head = initial;
    ++head.revision;
    CHECK(scene.compare(review).action == Action::Detour);
    head = initial;
    head.occupied = "another";
    CHECK(scene.compare(review).action == Action::Detour);
    head = initial;
    head.key += "/other";
    CHECK(scene.compare(review).action == Action::Detour);
    head = initial;
    const auto gap = scene.compare(review);
    REQUIRE(gap.action == Action::Sync);
    CHECK(gap.until <= start.until);
    scene.now += 400ms;
    CHECK(scene.compare(review).until == gap.until);
    scene.now = gap.until;
    CHECK(scene.compare(review).action == Action::Detour);
    next_leader_frame(scene, "B25-715");
    CHECK(scene.compare(review).action == Action::Detour);
}

TEST_CASE("On the small map only a clear exit can follow a moving leader",
          "[following-release][following-small]") {
    Frame before("resumed-216");
    const auto first = before.queue();
    REQUIRE(first.size() == 1);
    GrantWindow window(before.graph, 1.);
    CHECK_FALSE(released_part(before, window, first.front()).granted);
    Frame scene("resumed-217");
    const auto chain = scene.queue();
    REQUIRE(chain.size() == 1);
    const auto& head = chain.front();
    REQUIRE(head.free_edges == 2);
    const auto gate = released_part(scene, window, head);
    REQUIRE(gate.granted);
    REQUIRE(gate.released_nodes == scene.wanted.reached + 3);
    const auto stop = scene.wanted.nodes[gate.released_nodes - 1];
    CHECK(scene.graph.nodes[stop].id == "n048");

    SECTION("A new stationary robot covers the exit") {
        scene.fleet.push_back({"P", scene.graph.map_id, "n048", true, false});
        CHECK_FALSE(released_part(scene, window, head).granted);
    }
    SECTION("A different reservation now covers the exit") {
        scene.held.push_back({"P", "other/0/s0", scene.graph.map_id, scene.graph.version, {stop}, {}, 0});
        CHECK_FALSE(released_part(scene, window, head).granted);
    }
    SECTION("The footprint still covers the turn") {
        const auto owner = std::ranges::find(scene.fleet, head.robot, &TrafficOccupant::robot);
        REQUIRE(owner != scene.fleet.end());
        owner->radius = 10.;
        CHECK_FALSE(released_part(scene, window, head).granted);
    }
    SECTION("A different mission or reversal invalidates the snapshot") {
        const auto lead = std::ranges::find(scene.held, head.robot, &ProtectedRoute::robot);
        REQUIRE(lead != scene.held.end());
        const auto original = *lead;
        lead->key += "/new";
        CHECK_FALSE(released_part(scene, window, head).granted);
        *lead = original;
        lead->nodes[lead->reached + 1] = stop;
        CHECK_FALSE(released_part(scene, window, head).granted);
        *lead = original;
        lead->terminal_parking = true;
        lead->nodes.back() = scene.wanted.nodes.back();
        CHECK_FALSE(released_part(scene, window, head).granted);
        *lead = original;
        ++scene.wanted.version;
        CHECK_FALSE(released_part(scene, window, head).granted);
    }
    SECTION("A stop or a pause is not clearance") {
        for (auto state : {State::WaitingBase, State::Paused, State::Stopped, State::FieldStop,
                 State::Pending, State::OutOfSync, State::Unknown, State::Cycle, State::Idle, State::Fault}) {
            auto stale = head;
            stale.state = state;
            CHECK_FALSE(released_part(scene, window, stale).granted);
        }
        auto stale = head;
        stale.direction = Direction::Other;
        CHECK_FALSE(released_part(scene, window, stale).granted);
        stale = head;
        stale.progress = "different";
        CHECK_FALSE(released_part(scene, window, stale).granted);
        stale = head;
        stale.recheck_at = "missing";
        CHECK_FALSE(released_part(scene, window, stale).granted);
    }
}

TEST_CASE("B25 preserves the direct exit for a second pair, not a stop inside the crossing",
          "[following-release][following-b25]") {
    // У №6 в проходе 692 был только кандидат на остановку в n007.
    // Реальная выдача в 725 прошла сразу до n050.
    const auto& row = release_data("B25-692-direct");
    Frame before("B25-692-direct", &row);
    GrantWindow window(before.graph, 1.);
    const auto q = before.queue();
    REQUIRE(q.size() == 1);
    REQUIRE(q.front().robot == row.at("following").at("leader").get<std::string>());
    REQUIRE(q.front().state == State::Moving);
    REQUIRE(q.front().direction == Direction::Same);
    REQUIRE(window.is_junction(before.wanted.nodes[before.wanted.reached + 1]));
    CHECK_FALSE(released_part(before, window, q.front()).granted);

    const auto& after = release_data("B25-725-direct");
    Frame scene("B25-725-direct", &after);
    const auto chain = scene.queue();
    REQUIRE(chain.size() == 1);
    const auto& leader = chain.front();
    const auto gate = released_part(scene, window, leader);
    REQUIRE(gate.granted);
    CHECK(gate.released_nodes == after.at("gate").at("nodes").get<std::size_t>());
    CHECK(scene.graph.nodes.at(scene.wanted.nodes.at(gate.released_nodes - 1)).id == "n050");
    auto& reporting = scene.robots.at(leader.robot);
    reporting.set_paused(true);
    auto paused = scene.queue();
    REQUIRE(paused.size() == 1);
    CHECK_FALSE(released_part(scene, window, paused.front()).granted);
    reporting.set_paused(false);
    scene.moves.at(leader.robot).set_confirmed_revision(3);
    auto pending = scene.queue();
    REQUIRE(pending.size() == 1);
    CHECK_FALSE(released_part(scene, window, pending.front()).granted);
}

TEST_CASE("Each robot in a line needs its own confirmed free section", "[following-release]") {
    Scene s;
    auto& graph = s.graph;
    for (unsigned i = 0; i < 8; ++i) {
        const auto id = "P" + std::to_string(i);
        graph.node_index[id] = i;
        graph.nodes.push_back({id, 3. * i, 0});
        if (!i) continue;
        const auto e = "edge" + std::to_string(i);
        graph.edge_index[e] = i - 1;
        graph.edges.push_back({e, i - 1, i, 3.});
    }
    GrantWindow window(graph, 1.);
    const ProtectedRoute rear{"R", "r/0/s0", "road", 1, {0,1,2,3,4,5,6,7}, {0,1,2,3,4,5,6}, 0};
    const ProtectedRoute middle{"M", "m/0/s0", "road", 1, {1,2,3,4,5,6,7}, {1,2,3,4,5,6}, 1};
    s.held = {{"R", rear.key, "road", 1, {0}, {}, 0},
              {"M", middle.key, "road", 1, {1,2}, {1}, 1},
              {"F", "f/0/s0", "road", 1, {4,5,6,7}, {4,5,6}, 1}};
    s.fleet = {{"R","road","P0",false,true}, {"M","road","P2",false,true}, {"F","road","P5",false,true}};
    s.observe(s.held[0], rear, false);
    s.observe(s.held[1], middle, false);
    s.observe(s.held[2], s.held[2], true);
    const auto check = [&](const ProtectedRoute& path) {
        const auto chain = s.inspect(path);
        REQUIRE_FALSE(chain.empty());
        const FollowingRelease release{graph, window, s.fleet, s.held, path, chain.front()};
        return release.propose([](auto) { return true; }, [](auto) { return false; });
    };
    REQUIRE(s.inspect(rear).size() == 2);
    const auto front = check(middle);
    REQUIRE(front.granted);
    CHECK(front.released_nodes == 4); // M может доехать до P4.
    CHECK_FALSE(check(rear).granted); // Движение F не разрешает R занять P2.

    auto& active = s.held[1];
    active.nodes = {1,2,3,4};
    active.edges = {1,2,3};
    s.observe(active, middle, false);
    CHECK_FALSE(check(rear).granted);
    active.reached = 2;
    s.fleet[1].node = "P3";
    s.observe(active, middle, true);
    const auto last = check(rear);
    REQUIRE(last.granted);
    CHECK(last.released_nodes == 3); // Только теперь R может доехать до P2.
    CHECK(s.held.front().nodes.size() == 1); // Предложение само ничего не резервирует.
}
} // namespace
