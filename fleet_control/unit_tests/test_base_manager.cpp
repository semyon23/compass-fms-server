#include "missions/BaseApplication.hpp"
#include "ExecutionRecoveryFixture.hpp"
#include "missions/BaseManager.hpp"
#include "missions/ExecutionRecovery.hpp"
#include "traffic/DecisionRecord.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace {
using namespace traffic;
using namespace std::chrono_literals;

GrantDecision decide(GrantKind kind = GrantKind::Extension) {
    return grant_decision(kind, GrantClock::now(), 0, 1);
}

struct Scene {
    BaseManager manager;
    Graph graph;
    std::string id = "job", robot = "r";
    std::vector<std::string> nodes{"A", "B", "C", "E"}, edges{"AB", "BC", "CE"};
    fms::v1::MoveProgress progress;
    routing::Route via{{1, 3, 4}, {3, 4}};

    Scene() {
        graph.map_id = "map";
        graph.version = 2;
        graph.nodes = {{"A"}, {"B"}, {"C"}, {"D"}, {"E", 2, 1, 1.2}};
        graph.edges = {{"AB", 0, 1}, {"BC", 1, 2}, {"CE", 2, 4}, {"BD", 1, 3, 1, 0.6}, {"DE", 3, 4}};
        graph.node_index = {{"A", 0}, {"B", 1}, {"C", 2}, {"D", 3}, {"E", 4}};
        progress.set_last_node_index(1);
        progress.set_last_node_id("B");
        progress.set_total_nodes(4);
        progress.set_released_nodes(2);
        progress.set_revision(3);
        progress.set_confirmed_revision(3);
        progress.set_waiting_for_release(true);
        track();
    }

    void track() { manager.track(graph, {id, robot, 7, 0, progress, nodes, edges, true, true}); }
    const ProtectedRoute& held() const { return manager.routes().at(robot); }
    BaseGrant normal() const {
        return BaseGrant::extend(id, 0, progress, {robot, "job/7/s0", "map", 2, {0, 1, 2, 4}, {0, 1, 2}, 1});
    }
    BaseGrant detour() const {
        return BaseGrant::detour(id, 0, progress, graph, held(), via, 2).value();
    }
};

TEST_CASE_METHOD(Scene, "The grant, command and dispatch deadline become visible together", "[base-manager]") {
    const auto grant = normal();
    REQUIRE(manager.reserve(grant, progress, 7, decide(), {"peer/0/s0"}));
    REQUIRE(manager.commands().size() == 1);
    const auto& command = manager.commands().at(id);
    CHECK(command.request().released_nodes() == held().nodes.size());
    CHECK(command.request().revision() == 4);
    CHECK(command.protected_arrivals == std::vector<std::string>{"peer/0/s0"});
    CHECK_FALSE(command.requires_scope());
    CHECK_FALSE(manager.reserve(grant, progress, 7, decide(), {}));
    CHECK(manager.take_ready(GrantClock::now()) == id);
    CHECK_FALSE(manager.take_ready(GrantClock::now()));
    const auto bytes = command.request().SerializeAsString();

    // Нет ответа. Оставляем весь путь и повторяем тот же запрос.
    track();
    CHECK(held().edges == grant.route.edges);
    const auto retry = GrantClock::now() + 1s;
    CHECK(manager.schedule(id, retry));
    CHECK_FALSE(manager.schedule(id, retry + 1s));
    CHECK(manager.take_ready(retry) == id);
    CHECK(command.request().SerializeAsString() == bytes);
    manager.finish_command(id);
    CHECK(manager.commands().empty());
    CHECK(held().edges == grant.route.edges);
    CHECK_FALSE(manager.schedule(id, retry));
    manager.release_finished({});
    CHECK(manager.routes().contains(robot));
}

TEST_CASE_METHOD(Scene, "A rejected proposal cannot replace the old base", "[base-manager]") {
    const auto before = held();
    auto grant = normal();
    SECTION("same destination but an old edge changed") { grant.route.edges[0] = 4; }
    SECTION("old node changed") { grant.route.nodes[0] = 4; }
    SECTION("different attempt") { grant.route.key = "job/8/s0"; }
    SECTION("new owner") { grant.route.robot = "another"; }
    SECTION("other map") { ++grant.route.version; }
    SECTION("different step") { grant.request.set_move_node_id("s1"); }
    SECTION("new progress") { ++grant.route.reached; }
    SECTION("different release limit") { grant.request.set_released_nodes(3); }
    SECTION("empty extension") { grant.limit(2); }
    SECTION("unconfirmed previous base") { progress.set_confirmed_revision(2); }
    if (progress.confirmed_revision() != progress.revision()) {
        CHECK_THROWS_AS(manager.reserve(grant, progress, 7, decide(), {}), std::invalid_argument);
    } else {
        CHECK_FALSE(manager.reserve(grant, progress, 7, decide(), {}));
    }
    CHECK(held() == before);
    CHECK(manager.commands().empty());
    CHECK(manager.next_due() == GrantClock::time_point::max());
}

TEST_CASE_METHOD(Scene, "A partial grant on a detour preserves the complete horizon", "[base-manager]") {
    auto grant = detour();
    grant.limit(3);
    grant.merge_guard = MergeGuard{"peer", "other", "peer/0/s0", {"B","D"}};
    REQUIRE(manager.reserve(std::move(grant), progress, 7, decide(GrantKind::Detour), {}));
    auto* command = manager.pending(id);
    REQUIRE(command);
    REQUIRE(command->merge_guard);
    CHECK(command->merge_guard->mission == "peer");
    const auto& request = command->request();
    CHECK(request.released_nodes() == 3);
    CHECK(held().nodes == std::vector<std::uint32_t>{0, 1, 3});
    CHECK(held().edges == std::vector<std::uint32_t>{0, 3});
    const auto& tail = request.replace_tail();
    REQUIRE(tail.nodes_size() == 2);
    REQUIRE(tail.edges_size() == 2);
    CHECK(tail.from_index() == 1);
    CHECK(tail.nodes(0).node_id() == "D");
    CHECK_FALSE(tail.nodes(0).has_theta());
    CHECK(tail.nodes(1).node_id() == "E");
    CHECK(tail.nodes(1).theta() == 1.2);
    CHECK(tail.edges(0).maximum_speed() == 0.6);
    // В старой ревизии нет D. Запоздалый State не отменяет её резерв.
    track();
    CHECK(held().nodes.back() == 3);
    CHECK(nodes[2] == "C");
    progress.set_revision(4);
    progress.set_released_nodes(3);
    command->observe(progress);
    CHECK_FALSE(command->install_tail(progress, nodes, edges));
    progress.set_confirmed_revision(4);
    command->observe(progress);
    REQUIRE(command->install_tail(progress, nodes, edges));
    track();
    CHECK(nodes == std::vector<std::string>{"A", "B", "D", "E"});
    CHECK(held().nodes.back() == 3);
    CHECK_FALSE(manager.discard_detour(robot, request, 7, false));
}

TEST_CASE_METHOD(Scene, "The journal protects the reserved detour during cancellation", "[base-manager]") {
    const auto original = held();
    auto grant = detour();
    grant.route.terminal_parking = true;
    REQUIRE(manager.reserve(grant, progress, 7, decide(GrantKind::Deadlock), {}));
    const auto reserved = held();
    auto request = grant.request;
    SECTION("the command has never been staged") {
        REQUIRE(manager.discard_detour(robot, manager.commands().at(id).request(), 7, false));
        CHECK(held() == original);
        CHECK(manager.commands().empty());
        CHECK(manager.next_due() == GrantClock::time_point::max());
        return;
    }
    SECTION("journal write started and ACK missing") {
        CHECK_FALSE(manager.discard_detour(robot, request, 7, true));
    }
    SECTION("other attempt") {
        CHECK_FALSE(manager.discard_detour(robot, request, 8, false));
    }
    SECTION("same revision but a different tail") {
        request.mutable_replace_tail()->mutable_nodes(0)->set_node_id("C");
        CHECK_FALSE(manager.discard_detour(robot, request, 7, false));
    }
    CHECK(held() == reserved);
    REQUIRE(manager.pending(id));
    CHECK(manager.pending(id)->request().SerializeAsString() == grant.request.SerializeAsString());
}

TEST_CASE_METHOD(Scene, "A late response applies only to the same command", "[base-manager]") {
    auto grant = detour();
    grant.limit(3);
    auto sent = grant.request;
    REQUIRE(manager.reserve(std::move(grant), progress, 7, decide(GrantKind::Detour), {}));
    REQUIRE(manager.matching(sent) == manager.pending(id));
    SECTION("other mission") { sent.set_mission_id("peer"); }
    SECTION("other step") { sent.set_move_node_id("s1"); }
    SECTION("old revision") { sent.set_revision(3); }
    SECTION("different release limit") { sent.set_released_nodes(4); }
    SECTION("ordinary extension") { sent.clear_replace_tail(); }
    SECTION("same base and revision, different horizon") {
        sent.mutable_replace_tail()->mutable_nodes(1)->set_node_id("C");
    }
    CHECK_FALSE(manager.matching(sent));
    CHECK(manager.pending(id)->state() == ExtensionCommand::State::DispatchPending);
    CHECK(held().nodes == std::vector<std::uint32_t>{0, 1, 3});
}

TEST_CASE_METHOD(Scene, "Recovery cannot replace the tail or bypass the scope", "[base-manager]") {
    const auto decision = decide(GrantKind::Recovery);
    CHECK_FALSE(manager.reserve(detour(), progress, 7, decision, {}));
    auto grant = normal();
    grant.limit(3);
    REQUIRE(manager.reserve(grant, progress, 7, decision, {"arrival"}));
    const auto& command = manager.commands().at(id);
    CHECK(command.requires_scope());
    CHECK(command.request().released_nodes() == 3);
    CHECK(command.protected_arrivals == std::vector<std::string>{"arrival"});
    CHECK(held().edges.size() == 2);
}

TEST_CASE_METHOD(Scene, "A replacement must join the issued route on this map", "[base-manager]") {
    std::size_t count = 2;
    SECTION("wrong anchor") { via.nodes.front() = 0; }
    SECTION("different version") { ++graph.version; }
    SECTION("disconnected path") { via.edges[1] = 2; }
    SECTION("unknown node") { via.nodes[1] = 15; }
    SECTION("edge without endpoint") { via.nodes.pop_back(); }
    SECTION("no grant") { count = 0; }
    SECTION("grant beyond the horizon") { count = 3; }
    CHECK_FALSE(BaseGrant::detour(id, 0, progress, graph, held(), via, count));
    CHECK(manager.commands().empty());
    CHECK(held().nodes == std::vector<std::uint32_t>{0, 1});
}

TEST_CASE_METHOD(Scene, "Only a proven step transition may replace the old base", "[base-manager]") {
    const auto original = held();
    std::vector<execution_recovery::Grant> journal{{original}};
    auto next = progress;
    next.set_last_node_index(0);
    next.set_last_node_id("C");
    next.set_released_nodes(1);
    next.set_total_nodes(2);
    std::vector<std::string> path{"C", "E"}, links{"CE"};
    const BaseStep step{id, robot, 7, 1, next, path, links, true, true};
    CHECK_THROWS_AS(manager.track(graph, step), std::runtime_error);
    SECTION("previous step confirmed") {
        manager.track(graph, step, journal);
        CHECK(held().key == "job/7/s1");
        CHECK(held().nodes == std::vector<std::uint32_t>{2});
        return;
    }
    SECTION("bad old edge") { journal.front().base.edges.front() = 3; }
    SECTION("bad new step") { next.set_last_node_id("unknown"); }
    CHECK_THROWS_AS(manager.track(graph, step, journal), std::runtime_error);
    CHECK(held() == original);
}

TEST_CASE_METHOD(Scene, "Terminal reconciliation retains the last approach until handoff", "[base-manager]") {
    auto grant = normal();
    REQUIRE(manager.reserve(grant, progress, 7, decide(), {}));
    progress.set_released_nodes(4);
    progress.set_revision(4);
    progress.set_confirmed_revision(4);
    progress.set_last_node_index(3);
    progress.set_last_node_id("E");
    track();
    CHECK(held().reached == 2);
    auto old = held();
    old.reached = 1;
    REQUIRE(manager.restore_terminal(old, {}, false));
    CHECK(held().reached == 2);
    ++old.edges[1];
    CHECK_FALSE(manager.restore_terminal(old, {}, false));
    manager.handoff(id, robot);
    CHECK(manager.routes().empty());
    CHECK(manager.commands().empty());
    CHECK_FALSE(manager.take_ready(GrantClock::now()));
}

TEST_CASE("B18 issues exactly the recorded prefix of the winning robot", "[base-manager][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto frames = nlohmann::json::parse(std::ifstream(dir / "passage_order_b18.json"));
    const auto& frame = frames.at(GENERATE(0u, 1u));
    CAPTURE(frame.at("line"));
    const auto before = frame.at("before").get<ProtectedRoute>();
    const auto issued = frame.at("reserved").get<ProtectedRoute>();
    const auto revision = frame.at("revision").get<std::uint32_t>();
    const auto mission = before.key.substr(0, before.key.find('/'));
    BaseManager manager;
    manager.restore_missing(before);
    fms::v1::MoveProgress p;
    p.set_revision(revision - 1);
    p.set_confirmed_revision(revision - 1);
    p.set_released_nodes(before.nodes.size());
    p.set_total_nodes(issued.nodes.size());
    p.set_last_node_index(before.reached);
    auto grant = BaseGrant::extend(mission, 1, p, issued);
    REQUIRE(manager.reserve(std::move(grant), p, 0, decide(), {}));
    const auto& request = manager.commands().at(mission).request();
    CHECK(request.revision() == revision);
    CHECK(request.released_nodes() == issued.nodes.size());
    CHECK(request.move_node_id() == "s1");
    CHECK(manager.routes().at(before.robot) == issued);
}

using Guards = std::optional<std::vector<std::string>>;
Guards approve() { return std::vector<std::string>{"peer/0/s0"}; }

TEST_CASE_METHOD(Scene, "The planner receives the accepted boundary after admission", "[base-application]") {
    const TrafficSnapshot start(0, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const BaseApplication application{manager, &pass};
    const auto kind = GENERATE(GrantKind::Extension, GrantKind::Detour, GrantKind::Deadlock);
    const bool direct = kind == GrantKind::Extension;
    auto grant = direct ? normal() : detour();
    grant.merge_guard = MergeGuard{"peer", "other", "peer/0/s0", {"B","D"}};
    const auto applied = application.apply(grant, progress, 7, decide(kind), [&] {
        CHECK(grant.route.nodes.size() == 4);
        grant.limit(3);
        return approve();
    });
    REQUIRE(applied);
    CHECK(&applied->route == &held());
    CHECK(&applied->command == &manager.commands().at(id));
    CHECK(applied->route.nodes.size() == 3);
    CHECK(applied->route.nodes.back() == (direct ? 2 : 3));
    CHECK(start.base(robot).nodes.size() == 2);
    REQUIRE(pass.count() == 1);
    CHECK(pass.base(robot) == applied->route);
    CHECK(pass.changes_since(0).front().first == 2);
    const auto& request = applied->command.request();
    CHECK(request.released_nodes() == 3);
    CHECK(request.revision() == 4);
    CHECK(request.has_replace_tail() == !direct);
    if (!direct) CHECK(request.replace_tail().nodes_size() == 2);
    CHECK(applied->command.protected_arrivals == *approve());
    REQUIRE(applied->command.merge_guard);
    CHECK_FALSE(applied->command.requires_scope());

    // Даже при мгновенном подтверждении нужен новый снимок для второй выдачи.
    if (!direct) return;
    manager.finish_command(id);
    progress.set_released_nodes(3);
    progress.set_revision(4);
    progress.set_confirmed_revision(4);
    auto next = normal();
    CHECK_FALSE(application.apply(next, progress, 7, decide(), approve));
    CHECK(manager.commands().empty());
    CHECK(pass.count() == 1);
    CHECK(pass.base(robot) == held());
    const TrafficSnapshot fresh(1, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations refreshed(fresh);
    const BaseApplication current{manager, &refreshed};
    REQUIRE(current.apply(next, progress, 7, decide(), approve));
    CHECK(refreshed.base(robot).nodes.size() == 4);
    CHECK(pass.base(robot).nodes.size() == 3);
}

TEST_CASE_METHOD(Scene, "A refusal leaves the route, work view and outbox untouched", "[base-application]") {
    const auto original = held();
    auto bases = manager.routes();
    bool reject = false;
    bool expect_check = false;
    auto attempt = 7u;
    SECTION("exit blocked during admission") { reject = expect_check = true; }
    SECTION("attempt changed between planning and installation") { attempt = 8; expect_check = true; }
    SECTION("another robot's snapshot") { bases.clear(); }
    SECTION("the snapshot is no longer current") { bases.at(robot).reached = 0; }
    const TrafficSnapshot start(0, {}, bases, [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const BaseApplication application{manager, &pass};
    auto grant = normal();
    unsigned checked = 0;
    CHECK_FALSE(application.apply(grant, progress, attempt, decide(), [&]() -> Guards {
        ++checked;
        grant.limit(3);
        return reject ? std::nullopt : approve();
    }));
    CHECK(checked == (expect_check ? 1 : 0));
    CHECK(held() == original);
    CHECK(pass.held() == start.held());
    CHECK(pass.count() == 0);
    CHECK(manager.commands().empty());
    CHECK(manager.next_due() == GrantClock::time_point::max());
}

TEST_CASE_METHOD(Scene, "No reply reuses one command and keeps the accepted exit protected", "[base-application]") {
    const TrafficSnapshot start(0, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const BaseApplication application{manager, &pass};
    auto grant = detour();
    auto duplicate = grant;
    const auto result = application.apply(grant, progress, 7, decide(GrantKind::Detour), approve);
    REQUIRE(result);
    const auto saved = result->command.request();
    const auto reserved = result->route;
    REQUIRE(manager.take_ready(GrantClock::now()) == id);
    // После записи в журнал отсутствие ответа не разрешает освободить участок.
    CHECK_FALSE(manager.discard_detour(robot, saved, 7, true));
    track();
    const TrafficSnapshot later(1, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations retry_pass(later);
    const BaseApplication retry{manager, &retry_pass};
    unsigned checked = 0;
    CHECK_FALSE(retry.apply(duplicate, progress, 7, decide(GrantKind::Detour), [&] {
        ++checked;
        return approve();
    }));
    CHECK(checked == 0);
    CHECK(pass.count() == 1);
    CHECK(retry_pass.count() == 0);
    REQUIRE(manager.commands().size() == 1);
    const auto due = GrantClock::now() + 1s;
    REQUIRE(manager.schedule(id, due));
    CHECK(manager.take_ready(due) == id);
    CHECK_FALSE(manager.take_ready(due));
    auto* command = manager.matching(saved);
    REQUIRE(command);
    CHECK(command->request().SerializeAsString() == saved.SerializeAsString());
    command->observe(progress);
    CHECK(command->state() == ExtensionCommand::State::DispatchPending);
    progress.set_revision(4);
    progress.set_released_nodes(4);
    command->observe(progress);
    CHECK(command->state() == ExtensionCommand::State::RobotPending);
    CHECK(command->protected_arrivals == *approve());
    CHECK(held() == reserved);
    progress.set_confirmed_revision(4);
    command->observe(progress);
    CHECK(command->state() == ExtensionCommand::State::Confirmed);
    CHECK(held() == reserved);
}

TEST_CASE_METHOD(Scene, "Only scoped recovery can extend outside a traffic pass", "[base-application]") {
    const TrafficSnapshot start(0, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const BaseApplication normal_pass{manager, &pass}, recovery{manager, nullptr};
    const auto scoped = decide(GrantKind::Recovery);
    auto grant = normal();
    CHECK_FALSE(normal_pass.apply(grant, progress, 7, scoped, approve));
    CHECK_FALSE(recovery.apply(grant, progress, 7, decide(), approve));
    CHECK_FALSE(recovery.apply(grant, progress, 7, scoped, [] { return Guards{}; }));
    auto forbidden = detour();
    CHECK_FALSE(recovery.apply(forbidden, progress, 7, scoped, approve));
    CHECK(manager.commands().empty());
    CHECK(held() == start.base(robot));
    const auto applied = recovery.apply(grant, progress, 7, scoped, approve);
    REQUIRE(applied);
    CHECK(applied->command.requires_scope());
    CHECK(applied->command.protected_arrivals == *approve());
    CHECK(held().nodes.size() == 4);
    CHECK(pass.count() == 0);
}

TEST_CASE("A restart after logging an extension protects it until confirmation", "[base-application][execution-recovery]") {
    recovery_test::Trip trip;
    const auto first = execution_recovery::read_authority(
        trip.mission, trip.graph, std::span(trip.journal).first(1), 0);
    REQUIRE(first);
    const auto& old = first->steps.at(0).base;
    BaseManager manager;
    manager.restore_missing(old);
    fms::v1::MoveProgress previous;
    previous.set_last_node_id("B");
    previous.set_total_nodes(2);
    previous.set_released_nodes(1);
    previous.set_waiting_for_release(true);
    auto target = old;
    target.nodes = trip.nodes;
    target.edges = trip.edges;
    auto grant = BaseGrant::extend("trip", 0, previous, std::move(target));
    const TrafficSnapshot start(0, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const BaseApplication application{manager, &pass};
    const auto result = application.apply(grant, previous, 0, decide(), approve);
    REQUIRE(result);
    REQUIRE(result->command.request().SerializeAsString() == trip.journal.at(1).request_proto());

    // Новый процесс знает только журнал. Более старые данные не отменяют уже записанный путь.
    const auto recorded = trip.authority();
    REQUIRE(recorded);
    BaseManager restart;
    restart.restore_missing(recorded->steps.at(0).base);
    restart.restore_missing(old);
    const auto& held = restart.routes().at("r");
    CHECK(held.nodes == result->route.nodes);
    CHECK(held.edges == result->route.edges);
    CHECK(held.reached == 0);
    CHECK(restart.commands().empty());
    const BaseApplication recovery{restart, nullptr};
    auto repeated = BaseGrant::extend("trip", 0, previous, held);
    CHECK_FALSE(recovery.apply(repeated, previous, 0, decide(GrantKind::Recovery), approve));
    auto status = trip.cp.status();
    status.set_state(fms::v1::MISSION_STATE_RUNNING);
    status.set_current_node_id("s0");
    auto* step = status.mutable_steps(0);
    step->set_state(fms::v1::STEP_STATE_RUNNING);
    auto* move = step->mutable_move();
    move->set_last_node_index(0);
    move->set_last_node_id("B");
    move->set_confirmed_revision(0);
    const auto& executed = trip.cp.executed_mission();
    CHECK_FALSE(execution_recovery::resumable_step(*recorded, executed, status));
    move->set_confirmed_revision(1);
    CHECK(execution_recovery::resumable_step(*recorded, executed, status) == 0);
    CHECK(held.reached == 0);
    CHECK(restart.commands().empty());
}


TEST_CASE_METHOD(Scene, "The pass budget defers the next robot before admission", "[base-application]") {
    // Одинаковая геометрия на независимых картах. Число роботов больше бюджета одного прохода.
    for (std::size_t n = 0; n < PassReservations::limit; ++n) {
        auto extra = held();
        extra.robot = extra.map = std::to_string(n);
        extra.key = extra.robot + "/7/s0";
        manager.restore_missing(extra);
    }
    const TrafficSnapshot start(0, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations pass(start);
    const BaseApplication application{manager, &pass};
    for (std::size_t n = 0; n < PassReservations::limit; ++n) {
        const auto name = std::to_string(n);
        auto grant = normal();
        grant.route.robot = grant.route.map = name;
        grant.route.key = name + "/7/s0";
        grant.request.set_mission_id(name);
        REQUIRE(application.apply(grant, progress, 7, decide(), approve));
    }
    REQUIRE(pass.full());
    auto last = normal();
    int checks = 0;
    CHECK_FALSE(application.apply(last, progress, 7, decide(), [&] {
        ++checks;
        return approve();
    }));
    CHECK(checks == 0);
    CHECK(held() == start.base(robot));
    CHECK_FALSE(manager.commands().contains(id));
    const TrafficSnapshot next(1, {}, manager.routes(), [](const auto&) { return nullptr; });
    PassReservations fresh(next);
    const BaseApplication following{manager, &fresh};
    REQUIRE(following.apply(last, progress, 7, decide(), approve));
    CHECK(fresh.count() == 1);
    CHECK(manager.commands().size() == PassReservations::limit + 1);
}
} // namespace
