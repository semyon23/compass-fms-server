#include "missions/grants/ReservedExit.hpp"
#include "missions/BaseGrant.hpp"
#include "traffic/BaseBoundary.hpp"
#include "missions/RecoveryAssessment.hpp"
#include "traffic/JointPassage.hpp"
#include "traffic/TrafficSnapshot.hpp"
#include "unit_tests/ReplayScene.hpp"

#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using Json = nlohmann::json;
using namespace std::chrono_literals;

const Json& saved() {
    static const auto data = Json::parse(std::ifstream(
        std::filesystem::path(__FILE__).parent_path() / "fixtures" / "joint_approach_recheck.json"));
    return data;
}

struct Scene {
    const Json& row;
    Graph graph = replay::read_map(saved().at("map"));
    routing::Router router{graph, 1.};
    GrantWindow window{graph, 1.};
    ProtectedRoute wanted = row.at("wanted");
    const ProtectedRoute third = row.at("held").at(2);
    std::vector<ProtectedRoute> held;
    std::vector<TrafficOccupant> fleet;
    fms::v1::RobotStatus state;
    fms::v1::MoveProgress move;
    std::optional<ExtensionCommand> pending;
    const GrantTime queued{1s};
    GrantTime now = queued + 177ms;
    TrafficPassages claims;

    Scene(const Json& frame, bool next = false) : row(frame) {
        const auto& input = next ? row.at("next") : row;
        input.at("held").get_to(held);
        input.at("occupants").get_to(fleet);
        const auto& event = input.at("peer_state");
        state.set_robot_id(event.at("robot").get<std::string>());
        state.set_mission_id(row.at("peer").get<std::string>());
        state.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
        state.set_operating_mode(fms::v1::OPERATING_MODE_AUTOMATIC);
        state.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
        state.mutable_last_state_at()->set_seconds(1);
        state.set_paused(event.at("paused").get<bool>());
        state.set_last_node_id(event.at("node").get<std::string>());
        auto* order = state.mutable_observed_order();
        order->set_order_id(event.at("order").get<std::string>());
        order->set_update_id(event.at("update").get<std::uint32_t>());
        order->set_node_sequence(event.at("sequence").get<std::uint32_t>());
        const auto& p = input.at("peer_move");
        move.set_last_node_index(p.at("index").get<std::uint32_t>());
        move.set_last_node_id(p.at("node").get<std::string>());
        move.set_revision(p.at("revision").get<std::uint32_t>());
        move.set_confirmed_revision(p.at("confirmed").get<std::uint32_t>());
        move.set_released_nodes(p.at("released").get<std::uint32_t>());
        move.set_total_nodes(row.at("peer_plan").at("nodes").size());
        if (move.revision() != move.confirmed_revision()) make_pending();
        // По записи следующего кадра у третьего уже есть Y. Его прежний
        // horizon нужен только для сравнения с вариантом без этой выдачи.
        add_plan(row.at("third_plan"), third);
        add_plan(row.at(pending ? "peer_original" : "peer_plan"), held.at(1));
    }

    void add_plan(const Json& plan, const ProtectedRoute& base) {
        const std::vector<std::uint32_t> path = plan.at("nodes");
        for (auto i = base.reached; i < path.size(); ++i) {
            TrafficPassages::Direction direction{};
            if (i && i + 1 < path.size()) direction = {graph.nodes[path[i-1]].id, graph.nodes[path[i+1]].id};
            claims.add(graph.map_id, graph.nodes[path[i]].id, base.robot,
                i < base.nodes.size() ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail,
                direction);
        }
    }

    void make_pending() {
        fms::v1::MoveProgress before;
        before.set_released_nodes(1);
        before.set_total_nodes(row.at("peer_original").at("nodes").size());
        before.set_waiting_for_release(true);
        const auto& plan = row.at("peer_plan");
        const routing::Route side{plan.at("nodes"), plan.at("edges")};
        auto start = held.at(1);
        start.nodes.resize(1);
        start.edges.clear();
        const auto issued = BaseGrant::detour(state.mission_id(), 0, before, graph, start,
                                              side, JointPassage::exit_edges);
        REQUIRE(issued);
        REQUIRE(issued->route.nodes == held.at(1).nodes);
        for (const auto& node : issued->request.replace_tail().nodes()) {
            const auto index = graph.find_node(node.node_id());
            REQUIRE(index);
            claims.add(graph.map_id, graph.nodes[*index].id, held.at(1).robot, TrafficPassages::Part::Retained);
        }
        pending.emplace(issued->request, before, GrantTiming{{}, queued, 1});
        pending->observe(move);
        // MissionRunner не установит новый хвост в plan.progress до State.
        move = before;
        move.set_last_node_id(state.last_node_id());
    }

    auto find() {
        return ExitApproach::find(graph, router, window, claims, fleet, held, held.at(0), wanted,
            row.at("blocker").get<std::string>(), [&](const auto& exit) {
                return exit_status(graph, exit, row.at("peer").get<std::string>(), 0, move, state,
                    pending ? &*pending : nullptr, now, 1000);
            });
    }
};

TEST_CASE("Reconstruct the approach from current reservations without a saved turn", "[exit-approach]") {
    for (const auto& row : saved().at("cases")) {
        CAPTURE(row.at("lane"), row.at("pass"));
        Scene s{row};
        const auto before = s.held;
        const auto choice = s.find();
        REQUIRE(choice);
        const auto& [path, count] = choice->approach;
        CHECK(choice->peer == s.held[1].robot);
        CHECK(path.nodes == row.at("prior").at("path").at("nodes").get<std::vector<std::uint32_t>>());
        CHECK(path.edges == row.at("prior").at("path").at("edges").get<std::vector<std::uint32_t>>());
        REQUIRE(count == 2);
        CHECK(s.graph.nodes.at(path.nodes[count]).id == "B");
        CHECK(s.held == before);
        const auto expected = row.at("lane") == 5 ? ExitStatus::AwaitingState : ExitStatus::Confirmed;
        CHECK(choice->status == expected);
        if (s.state.paused()) {
            CHECK_FALSE(TrafficSnapshot::usable_at(&s.state, 1000));
            CHECK_FALSE(recovery_assessment::matches_move(s.state, s.state.mission_id(), 0, s.move));
        }
        const ProtectedRoute other = row.at("proposal");
        const auto crossing = std::span(other.nodes).subspan(s.held[2].edges.size());
        JointCycle cycle;
        cycle.hold(s.held.front(), std::span(path.nodes).first(count + 1));
        CHECK(cycle.blocker({s.graph, s.fleet}, other.robot, crossing));
        CHECK_FALSE(cycle.blocker({s.graph, s.fleet}, s.held[1].robot, s.held[1].nodes));
        CHECK_FALSE(FixedRouteGate{}.detour_approach_clear(s.graph, s.fleet, s.held, s.held.front(),
            path, 4, [](auto) { return true; }));
        // Реальное разрешение через Y менять нельзя. Меняем только его
        // в альтернативной проверке, сохраняя актуальные позиции и выезд.
        Scene later{row, true};
        REQUIRE(later.held[2] == row.at("granted").get<ProtectedRoute>());
        CHECK_FALSE(later.find());
        later.held[2] = s.held[2];
        const auto ready = later.find();
        REQUIRE(ready);
        CHECK(ready->status == ExitStatus::Confirmed);
        CHECK(ready->approach.released_edges == count);
    }
}

TEST_CASE("The boundary and the junction queue give the waiting robot the first crossing", "[exit-approach]") {
    for (const auto& row : saved().at("cases")) {
        CAPTURE(row.at("lane"), row.at("pass"));
        Scene s{row};
        if (s.pending) {
            // Рассматриваем приход State после отсрочки поперечной выдачи.
            Scene after{row, true};
            s.move = after.move;
            s.state = after.state;
            s.pending->observe(s.move);
            REQUIRE(s.pending->state() == ExtensionCommand::State::Confirmed);
            s.claims = {};
            s.add_plan(row.at("third_plan"), s.third);
            s.add_plan(row.at("peer_plan"), s.held[1]);
        }
        const auto result = s.find();
        REQUIRE(result);
        REQUIRE(result->status == ExitStatus::Confirmed);
        const auto& [route, end] = result->approach;
        const auto issued = std::span(s.held[0].nodes).subspan(s.held[0].reached);
        const BoundaryRequest request{.issued = issued, .path = {route.nodes, route.edges, 0},
            .clear = end, .order = {.at_entry = true}, .detour = true, .at_boundary = true};
        const auto boundary = choose_boundary(s.window, request, {
            .can_wait = [&](auto n) {
                return s.claims.can_wait(s.graph.map_id, s.graph.nodes.at(n).id, s.held[0].robot);
            },
            .parking = [&](auto i) { return s.graph.nodes.at(route.nodes.at(i)).id == "B"; },
            .opposing = [](auto) { return false; }});
        REQUIRE(boundary.edges == 2);
        const auto owner = junction_bid(s.window, s.graph.map_id,
            {std::span(route.nodes).first(end + 1), std::span(route.edges).first(end), 0},
            {row.at("owner_rank"), row.at("owner_wait_ms")}, true);
        const ProtectedRoute crossing = row.at("proposal");
        const auto anchor = s.third.edges.size();
        const auto nodes = std::span(crossing.nodes).subspan(anchor);
        const auto edges = std::span(crossing.edges).subspan(anchor);
        const auto third = junction_bid(s.window, s.graph.map_id,
            {nodes, edges, row.at("third_remaining")}, {row.at("third_rank"), 0}, true);
        CHECK(junction_order(std::array{third, owner}).front() == 1);
        CHECK(junction_order(std::array{owner, third}).front() == 0);
        // На записанном пути перед Y расположен другой перекрёсток H.
        CHECK(s.window.junction_end(std::span(s.third.nodes).last(1), nodes, 1, false,
                                    [](auto) { return true; }) == 0);
    }
}

TEST_CASE("The timer cannot renew a missing exit confirmation", "[exit-approach]") {
    Scene s{saved().at("cases").at(1)};
    REQUIRE(s.pending);
    REQUIRE(s.pending->state() == ExtensionCommand::State::RobotPending);
    REQUIRE(s.move.revision() == 0);
    REQUIRE(s.move.released_nodes() == 1);
    const auto deadline = s.queued + std::chrono::milliseconds(DetourTiming::max_exit_wait);
    s.now = deadline - 1ms;
    REQUIRE(s.find());
    s.now = deadline;
    CHECK_FALSE(s.find());
    s.now += 1s;
    CHECK_FALSE(s.find());
    s.pending.reset();
    CHECK_FALSE(s.find());
}

TEST_CASE("A newer State can keep the turn but cannot confirm the step alone", "[exit-approach]") {
    Scene s{saved().at("cases").at(1)};
    s.state.mutable_observed_order()->set_update_id(s.pending->request().revision());
    const auto choice = s.find();
    REQUIRE(choice);
    CHECK(choice->status == ExitStatus::AwaitingState);
    SECTION("foreign revision") { s.state.mutable_observed_order()->set_update_id(2); }
    SECTION("another position") { s.state.mutable_observed_order()->set_node_sequence(2); }
    SECTION("command refused") { s.pending->block("denied"); }
    SECTION("different reserved edge") { s.held.at(1).edges[1] = 0; }
    SECTION("missing command") { s.pending.reset(); }
    CHECK_FALSE(s.find());
}

TEST_CASE("New facts invalidate the approach even after a restart", "[exit-approach]") {
    Scene s{saved().at("cases").at(2)};
    REQUIRE(s.find());
    SECTION("foreign order") { s.state.mutable_observed_order()->set_order_id("other"); }
    SECTION("unconfirmed revision") { s.move.set_confirmed_revision(0); }
    SECTION("old state") { s.state.clear_last_state_at(); }
    SECTION("emergency") { s.state.mutable_safety()->set_field_violation(true); }
    SECTION("rejected update") { s.move.set_update_rejected("rejected"); }
    SECTION("completed exit") { s.held.at(1).reached = 2; }
    SECTION("another target map") { ++s.wanted.version; }
    SECTION("different map version") { ++s.held.at(1).version; }
    SECTION("no static obstacle") { s.fleet.at(2).stationary = false; }
    SECTION("waiting point needed by another robot") {
        s.claims.add(s.graph.map_id, "B", "other", TrafficPassages::Part::Retained);
    }
    SECTION("issued crossing") { s.held[2] = s.row.at("granted").get<ProtectedRoute>(); }
    CHECK_FALSE(s.find());
}
} // namespace
