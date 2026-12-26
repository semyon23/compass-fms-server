#include "traffic/HorizonWait.hpp"
#include "traffic/QueueRoute.hpp"
#include "unit_tests/ReplayScene.hpp"
#include "unit_tests/QueueReplay.hpp"

#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using Result = HorizonWait::Result;
using nlohmann::json;

const auto fixtures = std::filesystem::path(__FILE__).parent_path() / "fixtures";

const json& snapshot() {
    static const auto data = json::parse(std::ifstream(fixtures / "horizon_wait_b34.json"));
    return data;
}

struct Scene {
    const json& row = snapshot();
    Graph graph = replay::read_map(
        json::parse(std::ifstream(fixtures / row.at("mapFile").get<std::string>())).at("map"));
    GrantWindow window{graph, 1.};
    std::vector<ProtectedRoute> held = row.at("held");
    std::vector<ProtectedRoute> paths = row.at("paths");
    std::vector<TrafficOccupant> fleet = row.at("occupants");
    std::string self = row.at("self"), peer = row.at("peer");
    routing::Route via;
    std::size_t exit_edges = row.at("window");
    DetourObservation motion = replay::read_motion(row, base(peer));
    TrafficPassages claims;

    ProtectedRoute& base(const std::string& robot) {
        auto it = std::ranges::find(held, robot, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return *it;
    }

    ProtectedRoute& path(const std::string& robot) {
        auto it = std::ranges::find(paths, robot, &ProtectedRoute::robot);
        REQUIRE(it != paths.end());
        return *it;
    }

    Scene() {
        row.at("detour").at("nodes").get_to(via.nodes);
        row.at("detour").at("edges").get_to(via.edges);
        via.seconds = row.at("detour").at("seconds");
        rebuild();
    }

    void rebuild() {
        claims = {};
        for (const auto& p : paths) {
            const auto issued = base(p.robot).nodes.size();
            for (auto i = p.reached; i < p.nodes.size(); ++i) {
                TrafficPassages::Direction direction{};
                if (i >= issued && i && i + 1 < p.nodes.size())
                    direction = {graph.nodes.at(p.nodes[i - 1]).id, graph.nodes.at(p.nodes[i + 1]).id};
                const auto part =
                    i < issued ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail;
                claims.add(graph.map_id, graph.nodes.at(p.nodes[i]).id, p.robot, part, direction);
            }
        }
    }

    HorizonWait stop() { return {graph, window, claims, fleet, held, base(self)}; }
    Result check() { return stop().check(path(peer), motion, via, exit_edges); }

    // Подставляем только следующую подтверждённую base соседа. Робот на исходной точке остаётся.
    void advance(std::size_t index) {
        const auto& update = row.at("later").at(index);
        auto& b = base(peer);
        update.at("base").get_to(b);
        path(peer).reached = b.reached;
        motion.moving_order = DetourOrder{graph.version, update.at("revision")};
        motion.confirmed_exit_edges = b.edges.size() - b.reached;
        auto& body = *std::ranges::find(fleet, peer, &TrafficOccupant::robot);
        body.node = update.at("node");
        body.pose.reset();
        rebuild();
    }

    auto compare(std::string_view skip = {}, QueueRoute::Limit limit = {kForever, false}) {
        DepartureOrder order{.map = graph.map_id,
                             .version = graph.version,
                             .revision = row.at("revision"),
                             .checked_exits = true};
        std::vector<ProtectedRoute> waiting;
        for (const auto& m : row.at("sequence")) {
            if (m.at("robot").get<std::string>() == skip) continue;
            order.sequence.push_back({m.at("robot"), m.at("key"), m.at("anchor"), m.at("edges")});
            if (order.sequence.size() > 1) waiting.push_back(path(order.sequence.back().robot));
        }
        auto lead = replay::read_motion(row, base(order.sequence.front().robot));
        return QueueRoute{graph, window, fleet, held, order, lead, waiting}.compare(
            path(self), via, row.at("link").at("free_edges"), [&](auto offset) {
                const auto& wanted = path(self);
                const auto node = graph.nodes.at(wanted.nodes.at(wanted.reached + offset)).id;
                return claims.can_wait(graph.map_id, node, self) || (!offset && check() == Result::Clear);
            }, limit);
    }
};
} // namespace

TEST_CASE("B34 prices both delays before choosing a hold at the occupied stop",
          "[horizon-wait][queue-cost][decision-replay]") {
    Scene s;
    REQUIRE_FALSE(s.claims.can_wait(s.graph.map_id, "n071", s.self));
    REQUIRE(s.check() == Result::Clear);
    CHECK(s.stop().claimant() == s.peer);
    const auto choice = s.compare();
    REQUIRE(choice);
    REQUIRE(choice->wait);
    CHECK(choice->wait->delay == 31189);
    CHECK(choice->detour.delay == 50003);
    CHECK(choice->wait->extra_delay(choice->detour) == 0);
    CHECK(choice->wait->group.finish == 73241);
    CHECK(choice->detour.group.finish == 111410);
    CHECK(choice->wait->group.wait == 50822);
    CHECK(choice->detour.group.wait == 69636);
    CHECK(choice->available == 19355);
    CHECK(choice->budget == 19355);
    CHECK_FALSE(choice->approach);
    // В исходном заезде FMS сразу выбрала объезд. Проверяем новое решение на том же снимке.
    CHECK(s.row.at("decision").at("action") == "detour");
    CHECK(choice->action == QueueRoute::Action::Wait);
    CHECK_FALSE(choice->kept);
    CHECK_FALSE(s.claims.can_wait(s.graph.map_id, "n071", s.self));
}

TEST_CASE("B34 cannot renew a deadline or retain the stop when the other base advances",
          "[horizon-wait][queue-cost][decision-replay]") {
    Scene s;
    for (const Time left : {19355, 19000, 1, 0, -1}) {
        CAPTURE(left);
        const auto choice = s.compare({}, {left, true});
        REQUIRE(choice);
        CHECK(choice->available == std::max(Time{}, left));
        CHECK(choice->action == (left > 0 ? QueueRoute::Action::Wait : QueueRoute::Action::Detour));
    }

    // У №11 уже выдана новая base. Старый State ещё показывает прежний выезд.
    const auto previous = s.motion;
    s.advance(0);
    s.motion = previous;
    REQUIRE(s.check() == Result::Unconfirmed);
    const auto pending = s.compare({}, {19000, true});
    REQUIRE(pending);
    CHECK_FALSE(pending->wait);
    CHECK(pending->action == QueueRoute::Action::Detour);

    // Сохраняем исходную позицию №3. Меняем только резерв и подтверждение №11.
    for (const auto i : {0u, 1u}) {
        CAPTURE(i);
        s.advance(i);
        const auto changed = s.compare({}, {19000, true});
        REQUIRE(changed);
        CHECK_FALSE(changed->wait);
        CHECK_FALSE(changed->kept);
        CHECK(changed->action == QueueRoute::Action::Detour);
    }
}

TEST_CASE("A lower delay never overrides a blocked escape or a missing State",
          "[horizon-wait][queue-cost]") {
    Scene s;
    SECTION("exit blocked") {
        s.fleet.push_back(
            {.robot = "parked", .map = s.graph.map_id, .node = "n048", .stationary = true, .radius = .55});
    }
    SECTION("another claimant") {
        s.claims.add(s.graph.map_id, "n071", "other", TrafficPassages::Part::UnreleasedTail);
    }
    SECTION("peer paused") { s.motion.moving_order.reset(); }
    const auto choice = s.compare({}, {9000, true});
    REQUIRE(choice);
    CHECK_FALSE(choice->wait);
    CHECK_FALSE(choice->kept);
    CHECK(choice->action == QueueRoute::Action::Detour);
}

TEST_CASE("Recheck both exits on each State and each reservation", "[horizon-wait][decision-replay]") {
    Scene s;
    SECTION("same position, but the next base ends at the last approach") {
        s.advance(0);
        CHECK(s.check() == Result::LastApproach);
    }
    SECTION("the peer already holds the node") {
        s.advance(1);
        CHECK(s.check() != Result::Clear);
    }
    SECTION("the exit grant ends on the other route") {
        s.exit_edges = 1;
        CHECK(s.check() == Result::NoExit);
    }
    SECTION("no grant") {
        s.exit_edges = 0;
        CHECK(s.check() != Result::Clear);
    }
    SECTION("an idle body blocks the exit") {
        s.fleet.push_back(
            {.robot = "parked", .map = s.graph.map_id, .node = "n048", .stationary = true, .radius = .55});
        CHECK(s.check() != Result::Clear);
    }
    SECTION("a command in flight already retained this point") {
        s.claims.add(s.graph.map_id, "n071", s.peer, TrafficPassages::Part::Retained);
        CHECK(s.check() != Result::Clear);
    }
    SECTION("a third participant arrives") {
        s.claims.add(s.graph.map_id, "n071", "third", TrafficPassages::Part::UnreleasedTail,
                     {"n040", "n009"});
        CHECK(s.check() != Result::Clear);
    }
    SECTION("destination instead of transit") {
        auto& p = s.path(s.peer);
        p.nodes.resize(10);
        p.edges.resize(9);
        s.rebuild();
        CHECK(s.check() != Result::Clear);
    }
    SECTION("a stale route cannot authorize a hold") {
        ++s.path(s.peer).version;
        CHECK(s.check() != Result::Clear);
    }
    SECTION("unconfirmed extension") {
        s.motion.confirmed_exit_edges = 0;
        CHECK(s.check() != Result::Clear);
    }
    SECTION("the peer stopped or lost its current State") {
        s.motion.moving_order.reset();
        CHECK(s.check() != Result::Clear);
    }
    SECTION("the approach to the last stop is physically blocked") {
        s.fleet.push_back(
            {.robot = "parked", .map = s.graph.map_id, .node = "n050", .stationary = true, .radius = .55});
        CHECK(s.check() == Result::LastApproach);
    }
    SECTION("the end of the escape would take a third route") {
        s.claims.add(s.graph.map_id, "n048", "other", TrafficPassages::Part::UnreleasedTail);
        CHECK(s.check() == Result::NoExit);
    }
    SECTION("different State and base") {
        auto& body = *std::ranges::find(s.fleet, s.peer, &TrafficOccupant::robot);
        body.node = "n027";
        CHECK(s.check() != Result::Clear);
    }
    SECTION("a turn on the point is not a transit") {
        s.claims.add(s.graph.map_id, "n071", s.peer, TrafficPassages::Part::UnreleasedTail, {"n040", "n040"});
        CHECK(s.check() != Result::Clear);
    }
    SECTION("an unknown footprint is not a promise of clearance") {
        std::ranges::find(s.fleet, s.peer, &TrafficOccupant::robot)->radius.reset();
        CHECK(s.check() != Result::Clear);
    }
    SECTION("our robot has not reached the end of base") {
        --s.base(s.self).reached;
        CHECK(s.check() != Result::Clear);
    }
}

TEST_CASE("A shorter queue and a costlier detour can make the wait worthwhile", "[horizon-wait]") {
    Scene s;
    // Модельная проверка. Убираем одну заявку из очереди, но сохраняем корпуса и base.
    // Увеличиваем стоимость объезда за пределом выезда. Прямой путь не меняется.
    s.graph.edges.at(s.via.edges.at(s.exit_edges)).cost += 5.;
    const auto decision = s.compare("amr-05");
    REQUIRE(decision);
    REQUIRE(decision->wait);
    CHECK(decision->wait->delay < decision->available);
    CHECK(decision->action == QueueRoute::Action::Wait);
    s.advance(0);
    const auto near = s.compare("amr-05");
    REQUIRE(near);
    CHECK_FALSE(near->wait);
    CHECK(near->action == QueueRoute::Action::Detour);
}

TEST_CASE("Replay checks the exit instead of trusting a logged permission", "[horizon-wait]") {
    Scene s;
    json frame{{"window_edges", s.exit_edges},
               {"queue_horizon",
                {{"allowed", true},
                 {"exit_edges", s.exit_edges},
                 {"peer", s.path(s.peer)},
                 {"revision", s.motion.moving_order->revision},
                 {"confirmed_edges", s.motion.confirmed_exit_edges}}}};
    const GateResult gate{.granted = true, .detour = s.via};
    const auto replay_stop = [&] {
        return replay::horizon_wait(s.graph, s.window, s.fleet, s.held, s.base(s.self), frame, gate);
    };
    CHECK(replay_stop());
    s.fleet.push_back(
        {.robot = "block", .map = s.graph.map_id, .node = "n048", .stationary = true, .radius = .55});
    CHECK_FALSE(replay_stop());
}
