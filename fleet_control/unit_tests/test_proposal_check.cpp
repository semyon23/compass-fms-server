#include "missions/grants/JointStart.hpp"
#include "missions/PassHistory.hpp"
#include "missions/PassageOrder.hpp"
#include "missions/MoveObservation.hpp"
#include "traffic/admission/ProposalCheck.hpp"
#include "traffic/TrafficPassages.hpp"
#include "unit_tests/ReplayScene.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using Json = nlohmann::json;
using Issue = ProposalIssue;

Json fixture(const char* name) {
    return Json::parse(std::ifstream(std::filesystem::path(__FILE__).parent_path() / "fixtures" / name));
}

const Json& saved(const char* key) {
    static const auto frames = fixture("proposal_snapshots.json");
    return frames.at(key);
}

struct Frame {
    const Json& row;
    Graph graph = replay::read_map(fixture("following_queue.json").at("maps").at("B25"));
    routing::Router router{graph, 1.};
    GrantWindow window{graph, 1.};
    ProposalVersion version{row.at("pass"), 0};
    std::vector<TrafficOccupant> fleet = row.at("occupants");
    std::map<std::string, ProtectedRoute> held;

    explicit Frame(const char* name) : row(saved(name)) {
        for (auto base : row.at("held").get<std::vector<ProtectedRoute>>())
            REQUIRE(held.emplace(base.robot, base).second);
    }
    auto node(const char* name) const { return graph.find_node(name).value(); }

    // Из другого кадра допускается только геометрия альтернативы.
    // Резервы, подтверждения и старый префикс всегда принадлежат этому снимку.
    BaseProposal offer(const char* name, std::size_t count, const char* path = "wanted") const {
        const auto& source = saved(name);
        const auto wanted = source.at("wanted").get<ProtectedRoute>();
        auto route = held.at(wanted.robot);
        REQUIRE(wanted.key == route.key);
        const auto& edges = source.at(path).at("edges");
        const auto offset = std::string_view(path) == "wanted" ? route.edges.size() : 0;
        for (std::size_t i = 0; i < count; ++i) {
            const auto e = edges.at(i + offset).get<std::uint32_t>();
            REQUIRE(graph.edges.at(e).from == route.nodes.back());
            route.edges.push_back(e);
            route.nodes.push_back(graph.edges[e].to);
        }
        route.terminal_parking = wanted.terminal_parking && route.nodes.back() == wanted.nodes.back();
        return {route, version};
    }

    auto compare(std::initializer_list<BaseProposal> offers,
                 std::initializer_list<ParkingContinuation> paths = {},
                 std::span<const RequiredDeparture> exits = {}) {
        const auto before = held;
        const ProposalCheck check{graph, router, fleet, held, version};
        auto issue = check.inspect(offers, paths, exits);
        CHECK(held == before);
        return issue;
    }
};

TEST_CASE("A 930 compares two boundaries before the first reservation", "[proposal-check]") {
    Frame f("A-930-1");
    const auto full = f.offer("A-930-1", 6, "via");
    const auto short_base = f.offer("A-930-1", 2, "via");
    const auto ten = f.offer("A-1121-10", 2, "via");
    REQUIRE(f.row.at("following_chain").front().at("robot") == "amr-04");
    REQUIRE(short_base.route.nodes.back() == f.node("n047"));
    REQUIRE(ten.route.nodes.back() == f.node("n083"));
    REQUIRE_FALSE(f.compare({full}));
    REQUIRE_FALSE(f.compare({ten}));
    for (auto issue : {f.compare({full, ten}), f.compare({ten, full})}) {
        REQUIRE(issue);
        CHECK(issue->stage == Issue::Occupied);
        CHECK(issue->resource == "n049");
        CHECK_FALSE(issue->owner.empty());
    }
    CHECK_FALSE(f.compare({short_base, ten}));
    CHECK_FALSE(f.compare({ten, short_base}));
    // Проверка ресурсов прошла, но план №10 всё ещё содержит n047.
    // Результат более раннего кадра 929 не переносим в 930.
    const auto original = f.row.at("entry10").get<ProtectedRoute>();
    TrafficPassages claims;
    for (auto n : original.nodes)
        claims.add(f.graph.map_id, f.graph.nodes[n].id, original.robot, TrafficPassages::Part::UnreleasedTail);
    CHECK_FALSE(claims.can_wait(f.graph.map_id, "n047", short_base.route.robot));
    CHECK(claims.can_wait(f.graph.map_id, "n047", short_base.route.robot, original.robot));
    const auto behind = f.compare({f.offer("A-930-1", 2)});
    REQUIRE(behind);
    CHECK(behind->owner == "amr-04");
    CHECK(behind->resource == "n018");
    // У №2 ещё есть защита до n071. Ветвь №10 целиком выдавать нельзя.
    auto beyond = f.compare({short_base, f.offer("A-1121-10", 5, "via")});
    REQUIRE(beyond);
    CHECK(beyond->owner == "amr-05");
    CHECK(f.held.at("amr-05").nodes.back() == f.node("n071"));

    Frame earlier("A-929-1");
    CHECK_FALSE(earlier.held.contains("amr-03"));
    auto stale = f.compare({earlier.offer("A-929-1", 2, "via")});
    REQUIRE(stale);
    CHECK(stale->stage == Issue::Stale);
    Frame reserved("A-930-10");
    REQUIRE(reserved.held.at("amr-02") == full.route);
    ++reserved.version.grants;
    auto changed = reserved.compare({ten});
    REQUIRE(changed);
    CHECK(changed->stage == Issue::Stale);
    const auto retry = reserved.compare({reserved.offer("A-1121-10", 2, "via")});
    REQUIRE(retry);
    CHECK(retry->owner == "amr-02");
    CHECK(retry->resource == "n049");
    Frame later("A-936-2");
    CHECK_FALSE(later.compare({later.offer("A-936-2", 4, "via")}));
}

TEST_CASE("B38 843 and 844 keep the pending base and separate the common prefix", "[proposal-check]") {
    Frame before("B38-843-10"), after("B38-844-10");
    const auto three = before.offer("B38-843-3", 2);
    REQUIRE_FALSE(before.compare({three}));
    REQUIRE(after.held.at(three.route.robot) == three.route);
    REQUIRE(after.row.at("following_chain").front().at("state") == "pending");
    const auto direct = after.offer("B38-844-10", 3);
    const auto via = after.offer("B38-844-10", 3, "via");
    CHECK(direct.route == via.route);
    CHECK(direct.route.nodes.back() == after.node("n023"));
    REQUIRE_FALSE(after.compare({direct}));
    // Отсутствие конфликта на пути не означает разрешения остановиться.
    const auto one = after.row.at("opposing1").get<ProtectedRoute>();
    TrafficPassages claims;
    for (auto n : one.nodes)
        claims.add(after.graph.map_id, after.graph.nodes[n].id, one.robot, TrafficPassages::Part::UnreleasedTail);
    for (auto stop : {"n081", "n080", "n023"}) {
        CHECK_FALSE(claims.can_wait(after.graph.map_id, stop, direct.route.robot));
        const auto key = std::to_string(after.node(stop));
        const auto& evidence = after.row.at("can_wait").contains(key) ? after.row : before.row;
        CHECK(evidence.at("can_wait").at(key) == false);
    }
    CHECK_FALSE(after.compare({after.offer("B38-844-10", 4, "via")}));
    const auto blocked = after.compare({after.offer("B38-844-10", 7)});
    REQUIRE(blocked);
    CHECK(blocked->owner == three.route.robot);
    CHECK(blocked->resource == "n005");
}

TEST_CASE("A previous stop can lose its exit after a later arrival", "[proposal-check]") {
    Frame earlier("A-old-68-5"), f("A-old-72-7");
    const auto five = earlier.offer("A-old-68-5", 2);
    REQUIRE_FALSE(earlier.compare({five}));
    REQUIRE(f.held.at(five.route.robot) == five.route);
    const auto seven = f.offer("A-old-72-7", 2);
    CHECK_FALSE(f.compare({seven}));
    const ParkingContinuation exit{f.node("n063"), f.node("n066"), false, seven.route.robot};
    const auto shut = f.compare({seven}, {exit});
    REQUIRE(shut);
    CHECK(shut->stage == Issue::Continuation);
    CHECK(shut->robot == seven.route.robot);
    CHECK(shut->owner == five.route.robot);
    CHECK(shut->resource == "n066");
    // У другой пары уже есть конфликт. Его нельзя приписать независимой выдаче.
    auto occupied = f.held;
    occupied.at(seven.route.robot) = seven.route;
    const ProposalCheck isolated{f.graph, f.router, f.fleet, occupied, f.version};
    CHECK_FALSE(isolated.inspect({}, std::span(&exit, 1), {}));
    const auto stale = f.compare({seven}, {{f.node("n030"), exit.goal, false, exit.robot}});
    REQUIRE(stale);
    CHECK(stale->stage == Issue::Invalid);
}

TEST_CASE("A 562 first place did not produce a nonempty window", "[proposal-check]") {
    Frame f("A-old-562-7"), next("A-old-563-11"), last("A-old-564-7");
    REQUIRE(f.row.at("group_stop").at("first") == true);
    CHECK(f.row.at("window_edges") == 0);
    CHECK(saved("A-old-562-11").at("window_edges") == 0);
    auto empty = f.compare({f.offer("A-old-562-7", 0)});
    REQUIRE(empty);
    CHECK(empty->stage == Issue::Invalid);
    const auto both = f.compare({f.offer("A-old-562-11", 5), f.offer("A-old-562-7", 1)});
    REQUIRE(both);
    CHECK(both->stage == Issue::Occupied);
    CHECK(both->resource == "n009");
    const auto eleven = next.offer("A-old-563-11", 5);
    CHECK_FALSE(next.compare({eleven}));
    CHECK(last.held.at(eleven.route.robot).edges == eleven.route.edges);
    const auto conflict = last.compare({last.offer("A-old-564-7", 1)});
    REQUIRE(conflict);
    CHECK(conflict->owner == eleven.route.robot);
    CHECK_FALSE(last.compare({last.offer("A-old-564-7", 1, "via")}));
}

TEST_CASE("A 194 compares all three approaches with the departure from n067", "[proposal-check]") {
    Frame f("A-194-6");
    const auto eleven = f.offer("A-194-11", 3);
    const auto six = f.offer("A-194-6", 2, "via");
    const auto approach = f.offer("A-194-6", 1);
    const auto next = saved("A-287-11").at("wanted").get<ProtectedRoute>();
    REQUIRE(next.nodes.front() == f.node("n067"));
    REQUIRE(saved("A-194-11").at("parking").at("3") == false);
    REQUIRE(saved("A-195-11").at("parking").at("3") == true);
    REQUIRE(approach.route.nodes.back() == f.node("n005"));
    REQUIRE(six.route.nodes.back() == f.node("n004"));
    // Будущий шаг задаёт геометрию. Положения роботов и заявки берём до решения.
    auto check_exit = [&](Frame& current, std::initializer_list<BaseProposal> offers,
                          const std::vector<std::uint32_t>& six_path) {
        TrafficPassages claims;
        std::vector<ParkingContinuation> paths;
        for (const auto& [robot, base] : current.held) {
            if (robot == next.robot) continue;
            const auto nodes = robot == six.route.robot ? six_path :
                f.row.at("plans").at(robot).get<std::vector<std::uint32_t>>();
            if (base.nodes.back() != nodes.back()) paths.push_back({base.nodes.back(), nodes.back(), false, robot});
            for (auto n : std::span(nodes).subspan(base.reached))
                claims.add(f.graph.map_id, f.graph.nodes[n].id, robot, TrafficPassages::Part::Retained);
        }
        const RequiredDeparture exit{eleven.route.key, next, true, {current.window, {}, paths, [&](auto n) {
            return claims.can_wait(f.graph.map_id, f.graph.nodes[n].id, next.robot);
        }}};
        return current.compare(offers, {}, std::span(&exit, 1));
    };
    const auto original = f.row.at("plans").at(six.route.robot).get<std::vector<std::uint32_t>>();
    for (const auto& issue : {check_exit(f, {eleven}, original), check_exit(f, {approach, eleven}, original),
                              check_exit(f, {six, eleven}, original)}) {
        REQUIRE(issue);
        CHECK(issue->stage == Issue::Departure);
        CHECK(issue->resource == "n067");
        CHECK(issue->robot == next.robot);
    }
    Frame actual("A-195-11");
    REQUIRE(actual.held.at(six.route.robot) == six.route);
    // В проходе 195 пришло подтверждение ревизии 3. Только теперь заменяем хвост №6.
    auto updated = f.held.at(six.route.robot).nodes;
    const auto via = f.row.at("via").at("nodes").get<std::vector<std::uint32_t>>();
    updated.insert(updated.end(), via.begin() + 1, via.end());
    CHECK_FALSE(check_exit(actual, {actual.offer("A-195-11", 3)}, updated));
}

TEST_CASE("Projection rejects a replaced prefix and duplicate proposals", "[proposal-check]") {
    Frame f("A-930-1");
    const auto one = f.offer("A-930-1", 2, "via");
    auto invalid = one;
    invalid.route.key += "/obsolete";
    auto other_map = one;
    ++other_map.route.version;
    auto wrong_pass = one;
    ++wrong_pass.checked.pass;
    const auto stale = f.compare({wrong_pass});
    REQUIRE(stale);
    CHECK(stale->stage == Issue::Stale);
    for (const auto& result : {f.compare({one, one}), f.compare({invalid}), f.compare({other_map})}) {
        REQUIRE(result);
        CHECK(result->stage == Issue::Invalid);
    }
}

using Nodes = std::vector<std::uint32_t>;

struct JointScene {
    Frame f{"A-930-1"};
    Json data = fixture("joint_start_a.json");
    const ProtectedRoute& one = f.held.at("amr-02");
    const ProtectedRoute& ten = f.held.at("amr-03");
    TrafficPassages claims;
    routing::Route via;
    std::vector<std::string> planned;
    std::vector<Nodes> paths;
    std::vector<StoppedPassage> group;

    JointScene() {
        for (const auto& [robot, base] : f.held) {
            auto path = base.nodes;
            const auto tail = data.at("tails").at(robot).get<Nodes>();
            path.insert(path.end(), tail.begin(), tail.end());
            for (auto i = base.reached; i < path.size(); ++i) {
                TrafficPassages::Direction direction{};
                if (i && i + 1 < path.size())
                    direction = {f.graph.nodes[path[i-1]].id, f.graph.nodes[path[i+1]].id};
                const auto part = i < base.nodes.size() ? TrafficPassages::Part::Retained
                                                        : TrafficPassages::Part::UnreleasedTail;
                claims.add(f.graph.map_id, f.graph.nodes[path[i]].id, robot, part, direction);
            }
        }
        for (const auto& item : data.at("members")) {
            paths.push_back(item.at("nodes").get<Nodes>());
            const auto& base = f.held.at(item.at("robot").get<std::string>());
            group.push_back({paths.back(), {item.at("rank"), item.at("wait_ms")},
                GrantWindow::PassageEdges(item.at("shared").get<unsigned long long>()),
                item.at("ready"), false, {}, 0, true, base.robot});
        }
        via.nodes = f.row.at("via").at("nodes").get<Nodes>();
        via.edges = f.row.at("via").at("edges").get<Nodes>();
        via.seconds = f.router.path_seconds(via.edges);
        for (auto edge : f.row.at("entry10").at("edges").get<Nodes>()) planned.push_back(f.graph.edges.at(edge).id);
    }

    auto choose(const JointAdmission& admit) {
        const auto first = first_stopped_exit(f.window, group, [&](auto i, auto at) {
            const auto node = group[i].nodes[at];
            return claims.can_wait(f.graph.map_id, f.graph.nodes[node].id, group[i].robot) &&
                std::ranges::none_of(group, [&](const auto& other) {
                    return other.robot != group[i].robot && std::ranges::find(other.nodes, node) != other.nodes.end();
                });
        });
        REQUIRE(first);
        REQUIRE(first->member == 0);
        REQUIRE(first->edges == 6);
        REQUIRE(joint_opponent(group, *first) == 1);
        return joint_passage(f.graph, f.router, f.window, claims, one, via, first->edges, ten, planned, admit);
    }

    // В n065 заканчивается первый шаг №8. №2 едет туда же.
    // Следующий шаг №8 нужен для проверки выезда, но не занимает путь.
    auto departure() const {
        auto next = f.held.at("amr-06");
        next.key.back() = '1';
        next.reached = 0;
        next.nodes = paths.back();
        next.edges.clear();
        for (std::size_t i = 1; i < next.nodes.size(); ++i) {
            const auto edge = std::ranges::find_if(f.graph.edges, [&](const auto& e) {
                return e.from == next.nodes[i-1] && e.to == next.nodes[i];
            });
            REQUIRE(edge != f.graph.edges.end());
            next.edges.push_back(edge - f.graph.edges.begin());
        }
        return next;
    }

    bool compatible(std::span<const ProtectedRoute> routes) {
        const auto next = departure();
        std::vector<BaseProposal> offers;
        for (const auto& route : routes) offers.push_back({route, f.version});
        std::vector<ParkingContinuation> others;
        for (const auto& [robot, base] : f.held) {
            if (robot == next.robot) continue;
            const auto p = std::ranges::find(routes, robot, &ProtectedRoute::robot);
            const auto& current = p == routes.end() ? base : *p;
            if (robot == ten.robot && !f.window.inside_corridor(current.nodes.back())) continue;
            others.push_back({current.nodes.back(), data.at("tails").at(robot).back(), false, robot});
        }
        const RequiredDeparture exit{f.held.at(next.robot).key, next, true, {f.window, {}, others, [&](auto n) {
            return claims.can_wait(f.graph.map_id, f.graph.nodes[n].id, next.robot);
        }}};
        auto all = others;
        all.push_back({next.nodes.front(), next.nodes.back(), false, next.robot});
        const ProposalCheck check{f.graph, f.router, f.fleet, f.held, f.version};
        auto issue = check.inspect(offers, all, std::span(&exit, 1));
        if (issue) {
            CAPTURE(issue->robot, issue->resource, issue->owner);
            CHECK_FALSE(issue.has_value());
        }
        return !issue;
    }
};

TEST_CASE("A 930 and 931 compare the side exit alone and with the approach", "[joint-boundary-choice]") {
    JointScene scene;
    auto& f = scene.f;
    const auto held = f.held;
    const auto& start = scene.data.at("start");
    REQUIRE(start[1].at("at_ms").get<Time>() - start[0].at("at_ms").get<Time>() == 16);
    for (const auto& update : start) {
        const auto peer = update.at("occupant").get<TrafficOccupant>();
        auto robot = std::ranges::find(f.fleet, peer.robot, &TrafficOccupant::robot);
        REQUIRE(robot != f.fleet.end());
        // Контрфакт для 931. Ничего не выдавали в 930. Меняем только State и статус №10.
        *robot = peer;
        f.version.pass = update.at("pass");
        scene.group[1].ready = update.at("move").at("waiting");
        std::vector<std::size_t> checked;
        auto pair = scene.choose([&](auto routes) {
            checked.push_back(routes.size());
            REQUIRE(routes.front().robot == scene.ten.robot);
            return scene.compatible(routes);
        });
        REQUIRE(checked == std::vector<std::size_t>{1, 2});
        REQUIRE(pair);
        CHECK(pair->approach == 2);
        CHECK(scene.via.nodes.at(pair->approach) == f.node("n047"));
        CHECK(pair->side.nodes.at(1) == f.node("n049"));
        CHECK(pair->side.nodes.at(2) == f.node("n083"));
        CHECK(pair->side.nodes.back() == f.node("n059"));
        const auto original = f.row.at("entry10").at("edges").get<Nodes>();
        CHECK(pair->side.seconds < f.router.path_seconds(original));
        CHECK_FALSE(scene.claims.can_wait(f.graph.map_id, "n047", scene.one.robot));
        CHECK(f.held == held);
    }
    // Фактическую длинную base из архива нельзя отозвать для нового варианта.
    Frame after("A-930-10");
    const auto issue = after.compare({after.offer("A-1121-10", 2, "via")});
    REQUIRE(issue);
    CHECK(issue->stage == Issue::Occupied);
}

TEST_CASE("A 930 either rejection cancels the joint variant", "[joint-boundary-choice]") {
    JointScene scene;
    for (std::size_t refused : {1, 2}) {
        std::size_t checks = 0;
        CHECK_FALSE(scene.choose([&](auto routes) { ++checks; return routes.size() != refused; }));
        CHECK(checks == refused);
    }
}

TEST_CASE("A 930 and 931 wait only for the missing part of the same start", "[joint-boundary-choice]") {
    JointScene scene;
    const auto& events = scene.data.at("start");
    const auto id = saved("A-930-10").at("mission").get<std::string>();
    fms::v1::RobotStatus state;
    state.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
    state.set_operating_mode(fms::v1::OPERATING_MODE_AUTOMATIC);
    state.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
    state.set_mission_id(id);
    state.set_localized(true);
    auto observe = [&](const Json& event) {
        const auto& peer = event.at("occupant");
        state.set_robot_id(peer.at("robot").get<std::string>());
        state.set_last_node_id(peer.at("node").get<std::string>());
        state.mutable_pose()->set_map_id(peer.at("map").get<std::string>());
        state.mutable_pose()->set_x(peer.at("pose").at("x"));
        state.mutable_pose()->set_y(peer.at("pose").at("y"));
        auto order = state.mutable_observed_order();
        order->set_idle(peer.at("stationary"));
        order->set_order_id(peer.at("pose").at("order").get<std::string>());
        order->set_node_sequence(peer.at("pose").at("sequence"));
        order->set_update_id(event.at("update"));
    };
    fms::v1::MoveProgress move;
    move.set_total_nodes(scene.planned.size() + 1);
    move.set_released_nodes(events[0].at("move").at("released"));
    move.set_last_node_id(events[0].at("move").at("node").get<std::string>());
    const auto waiting = [&] { return awaiting_joint_start(scene.f.graph, id, 0, move, state); };
    const auto ready = [&] {
        return MoveObservation{scene.f.graph, scene.ten, state, move, id, 0, 0, 0}.revision(1, 0).has_value();
    };
    observe(events[0]);
    REQUIRE(waiting());
    CHECK_FALSE(ready());
    state.mutable_observed_order()->set_idle(false);
    CHECK_FALSE(waiting());
    observe(events[0]);
    move.set_waiting_for_release(true);
    CHECK(waiting());
    CHECK_FALSE(ready());
    move.set_waiting_for_release(false);
    observe(events[1]);
    CHECK(waiting());
    CHECK_FALSE(ready());
    state.mutable_observed_order()->set_update_id(1);
    CHECK_FALSE(waiting());
    observe(events[1]);
    move.set_waiting_for_release(events[1].at("move").at("waiting"));
    CHECK_FALSE(waiting());
    CHECK(ready());
    move.set_revision(1);
    CHECK_FALSE(waiting());
    CHECK_FALSE(ready());

    PassHistory history;
    const JointBoundary boundary{scene.one.key, scene.one.version, 0};
    const auto active = [](const auto&) { return true; };
    REQUIRE(history.defer_once("one", boundary));
    (void)history.begin(active, true);
    CHECK(history.defer_once("one", boundary));
    (void)history.begin(active);
    CHECK_FALSE(history.defer_once("one", boundary));
}

struct LaneOrder {
    const Json data = fixture("joint_order_lane2.json");
    Graph graph = replay::read_map(data.at("map"));
    const std::string owner = data.at("owner"), peer = data.at("peer");
    const std::vector<TrafficOccupant> fleet = data.at("occupants");
    std::vector<ProtectedRoute> held = data.at("held");
    const ProtectedRoute third = data.at("proposal");
    const routing::Route route{data.at("path").at("nodes"), data.at("path").at("edges"),
                               data.at("path").at("seconds")};
    const std::size_t count = data.at("count");
    PassHistory history;
    PassageOrder order;
    JointCycle cycle;
    std::uint64_t epoch = 9;
    JointProgress waiting{held.at(0), data.at("owner_move").at("revision"),
                          data.at("owner_move").at("confirmed"), {}, data.at("owner_move").at("waiting")};
    JointProgress leaving{held.at(1), data.at("peer_before").at("revision"),
                          data.at("peer_before").at("confirmed"),
                          data.at("exit_revision").get<std::uint32_t>(), true};
    bool available = true;
    const JointBoundary boundary{waiting.base.key, waiting.base.version, waiting.revision};

    LaneOrder() {
        // Проход 124. Резерв выезда уже есть. Подъезд пока только выбран.
        history.expect_approach(owner, {boundary, epoch, peer, leaving.base.key, *leaving.pending,
            {route, count}, waiting.base.robot, leaving.base.robot});
    }

    auto wake(bool early = true) {
        cycle.clear();
        const auto running = [](const auto&) { return true; };
        order.begin(epoch, running);
        auto ready = history.begin(running, early, [&](const auto& id) { return id == peer && leaving.pending; });
        const auto read = [&](const std::string& id) -> std::optional<JointProgress> {
            if (id == owner) return waiting;
            if (id == peer && available) return leaving;
            return {};
        };
        if (early) history.restore_approaches(ready, {epoch, cycle, read, [&](const auto& id) {
            order.postpone(id, PassageOrder::Wait::Approach);
        }});
        return ready;
    }

    void confirm() {
        leaving.pending.reset();
        leaving.revision = data.at("peer_after").at("revision");
        leaving.confirmed = data.at("peer_after").at("confirmed");
    }

    auto competing_tail() const {
        return std::span(third.nodes).subspan(held.at(2).edges.size());
    }

    bool clear(const JointApproach& hint, bool stop = true) const {
        const auto& [path, edges] = hint.approach;
        return FixedRouteGate{}.detour_approach_clear(graph, fleet, held, waiting.base, path, edges,
            [&](auto node) { return stop && graph.nodes.at(node).id == "B"; });
    }
};

TEST_CASE("Lane 2 passes 124 to 126 keep the checked approach until the exit reply", "[joint-approach-order]") {
    LaneOrder s;
    const auto& passes = s.data.at("passes");
    for (std::size_t i = 0; i != 3; ++i) {
        REQUIRE(passes.at(i).at("pass") == 124 + i);
        REQUIRE(passes.at(i).at("due_us") == passes.front().at("due_us"));
        REQUIRE(passes.at(i).at("start_us") < passes.at(i).at("due_us"));
        REQUIRE(passes.at(i).at("early").get<bool>());
    }
    const auto before = s.held;
    const DepartureGeometry geometry{s.graph, s.fleet};
    const auto crossing = [&] { return s.cycle.blocker(geometry, s.third.robot, s.competing_tail()); };
    // На 125 пришёл посторонний State. Не теряем Y и не блокируем свободный C → H.
    REQUIRE(s.wake().empty());
    REQUIRE(crossing());
    CHECK(*crossing() == s.waiting.base.robot);
    CHECK(s.order.postponed(s.owner));
    CHECK_FALSE(s.order.postponed("c-third"));
    CHECK_FALSE(s.cycle.blocker(geometry, s.third.robot, s.competing_tail().first(2)));
    CHECK_FALSE(s.cycle.blocker(geometry, s.third.robot, std::span(s.route.nodes).subspan(s.count + 1)));
    CHECK_FALSE(s.cycle.blocker(geometry, s.waiting.base.robot, s.route.nodes));
    // На 126 проверяем вариант без конфликтующего продления третьему.
    s.confirm();
    const auto ready = s.wake();
    REQUIRE(ready.size() == 1);
    REQUIRE(crossing());
    CHECK_FALSE(s.order.postponed(s.owner));
    const auto& hint = ready.at(s.owner);
    REQUIRE(hint.matches(s.boundary, s.epoch, s.leaving.base, s.leaving.confirmed));
    CHECK(s.clear(hint));
    CHECK_FALSE(s.clear(hint, false));
    CHECK(s.held == before);
    // В реальном журнале Y уже выдан. Действующую base менять нельзя.
    s.held.at(2) = s.data.at("granted").get<ProtectedRoute>();
    CHECK_FALSE(s.clear(hint));
    CHECK(s.wake().empty());
    CHECK(s.cycle.empty());
}

TEST_CASE("A pending exit cannot renew the deadline or survive a lost snapshot", "[joint-approach-order]") {
    LaneOrder s;
    s.leaving.revision = *s.leaving.pending;
    for (int i = 0; i != 3; ++i) {
        REQUIRE(s.wake().empty());
        REQUIRE_FALSE(s.cycle.empty());
    }
    SECTION("periodic review ends priority while the exit is still pending") {
        (void)s.wake(false);
        CHECK_FALSE(s.order.postponed(s.owner));
    }
    SECTION("recovery discards the intention and retains the actual exit") {
        s.history.pause();
        CHECK(s.wake().empty());
    }
    CHECK(s.cycle.empty());
    CHECK(s.leaving.base.edges.size() == 2);
    s.confirm();
    CHECK(s.wake().empty());
    CHECK(s.cycle.empty());
}

TEST_CASE("An early event drops an invalid joint approach immediately", "[joint-approach-order]") {
    LaneOrder s;
    SECTION("new stream") { ++s.epoch; }
    SECTION("new assignment") { s.held[0].robot += "-new"; }
    SECTION("different owner revision") { ++s.waiting.revision; ++s.waiting.confirmed; }
    SECTION("different step") { s.held[1].key += "-retry"; }
    SECTION("another map version") { ++s.held[1].version; }
    SECTION("other pending revision") { ++*s.leaving.pending; }
    SECTION("owner has moved") { s.waiting.at_boundary = false; }
    SECTION("unavailable peer") { s.available = false; }
    SECTION("missing acknowledgement") { s.leaving.pending.reset(); }
    SECTION("withdrawn exit") { s.held[1].edges.clear(); }
    REQUIRE(s.wake().empty());
    CHECK(s.cycle.empty());
    CHECK_FALSE(s.order.postponed(s.owner));
    s.confirm();
    CHECK(s.wake().empty());
    CHECK(s.cycle.empty());
}

} // namespace
