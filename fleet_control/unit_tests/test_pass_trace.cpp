#include "traffic/GrantQueue.hpp"
#include "missions/BaseApplication.hpp"
#include "traffic/BaseBoundary.hpp"
#include "traffic/FirstPassage.hpp"
#include "ReplayScene.hpp"
#include "missions/PassTrace.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/DepartureQueue.hpp"
#include "traffic/JointBase.hpp"
#include "traffic/TrafficSnapshot.hpp"
#include <catch2/generators/catch_generators.hpp>
#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using replay::json;

// На записанных кадрах результат допуска известен.
auto allowed() { return std::optional(std::vector<std::string>{}); }

json fixture(const std::string& name) {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures" / name);
    REQUIRE(in.good());
    return json::parse(in);
}

// Реальные маршруты на входе в расчёт группы. Эталонные order храним отдельно.
struct Sample {
    const json data = fixture("traffic_pass_b19_a.json");
    const json map = fixture(data.at("mapFile").get<std::string>()).at("map");
    const Graph graph = replay::read_map(map);
    const GrantWindow window{graph, map.at("speed").get<double>()};
    const json frame;
    BaseManager manager;
    replay::PassTrace trace;
    std::vector<json> events;

    explicit Sample(const char* series) : frame(std::string_view(series) == "B31" ? fixture("departure_b31.json") : data.at(series)) {
        std::string ids;
        for (const auto& row : frame.at("held")) {
            const auto base = row.get<ProtectedRoute>();
            manager.restore_missing(base);
            ids += base.key.substr(0, base.key.find('/')) + ",";
        }
        trace.configure(ids, [&](const auto& s) { events.push_back(json::parse(s)); });
        trace.begin();
    }

    TrafficSnapshot snapshot() const {
        return {frame.at("at_ms").get<std::int64_t>(), frame.at("occupants").get<std::vector<TrafficOccupant>>(),
                manager.routes(), [](const auto&) { return nullptr; }};
    }

    void check_order(const ProtectedRoute& before, const json& expected) const {
        const auto& base = manager.routes().at(before.robot);
        const auto& cmd = manager.commands().at(before.key.substr(0, before.key.find('/')));
        const auto& request = cmd.request();
        REQUIRE(cmd.state() == ExtensionCommand::State::DispatchPending);
        CHECK(request.mission_id() + "-" + request.move_node_id() == expected.at("order").get<std::string>());
        CHECK(request.revision() == expected.at("revision"));
        REQUIRE(request.released_nodes() == base.nodes.size());
        REQUIRE(base.nodes.size() > before.nodes.size());
        REQUIRE(base.edges.size() > before.edges.size());
        REQUIRE(std::equal(before.nodes.begin(), before.nodes.end(), base.nodes.begin()));
        REQUIRE(std::equal(before.edges.begin(), before.edges.end(), base.edges.begin()));
        CHECK(base.reached == before.reached);
        std::vector<std::string> names;
        for (auto v : std::span(base.nodes).subspan(before.edges.size())) names.push_back(graph.nodes.at(v).id);
        CHECK(names == expected.at("released").get<std::vector<std::string>>());
    }
};

BaseGrant::Progress progress(const ProtectedRoute& base, std::size_t total, unsigned revision) {
    BaseGrant::Progress p;
    p.set_revision(revision);
    p.set_confirmed_revision(revision);
    p.set_total_nodes(total);
    p.set_released_nodes(base.nodes.size());
    p.set_last_node_index(base.reached);
    p.set_waiting_for_release(true);
    return p;
}

struct Group {
    std::vector<StoppedPassage> stops;
    void index() {
        for (auto& s : stops) {
            s.first_common = s.edges.size();
            for (const auto& other : stops) if (s.robot != other.robot) {
                s.shared |= opposing_edges_for(s.nodes, other.nodes);
                const auto p = std::ranges::find_first_of(s.nodes, other.nodes);
                s.first_common = std::min(s.first_common, std::size_t(p - s.nodes.begin()));
            }
        }
    }

    bool outside(std::size_t i, std::size_t end) const {
        const auto& s = stops.at(i);
        return std::ranges::none_of(stops, [&](const auto& other) {
            return s.robot != other.robot && std::ranges::contains(other.nodes, s.nodes[end]);
        });
    }

    bool safe(const Graph& graph, const TrafficSnapshot& snapshot, std::size_t i, std::size_t n) const {
        return outside(i, n) && FixedRouteGate{}.check(graph, snapshot.occupants(), snapshot.held(),
            prefix(snapshot, i, n)).granted;
    }

    ProtectedRoute prefix(const TrafficSnapshot& snapshot, std::size_t i, std::size_t count) const {
        const auto& s = stops.at(i);
        auto base = snapshot.base(std::string(s.robot));
        REQUIRE(s.nodes.front() == base.nodes.back());
        REQUIRE(count <= s.edges.size());
        base.nodes.insert(base.nodes.end(), s.nodes.begin() + 1, s.nodes.begin() + count + 1);
        base.edges.insert(base.edges.end(), s.edges.begin(), s.edges.begin() + count);
        return base;
    }
};

std::size_t approach_limit(const StoppedPassage& s, const StoppedPassage& leader, std::size_t end) {
    const auto limit = passage::approach_limit(s.nodes, leader.nodes.first(end + 1));
    REQUIRE(limit);
    return *limit;
}

auto read_queue(const Sample& sample, const TrafficSnapshot& snapshot) {
    const auto& rows = sample.frame.at("members");
    REQUIRE(rows.size() == 4);
    // Как в IntersectionAdmission, вход упорядочен по идентификатору миссии.
    // Приоритет и длину выезда определяет сам алгоритм.
    REQUIRE(std::ranges::is_sorted(rows, {}, [](const auto& m) { return m.at("mission"); }));
    std::vector<ProtectedRoute> wanted;
    for (const auto& row : rows) wanted.push_back(row.at("wanted").get<ProtectedRoute>());
    Group group;
    for (std::size_t i = 0; i < wanted.size(); ++i) {
        const auto& r = wanted[i];
        const auto& row = rows.at(i);
        const auto& base = snapshot.base(r.robot);
        REQUIRE(base.reached == base.edges.size());
        REQUIRE(row.at("base_request").get<bool>());
        const auto edges = std::span(r.edges).subspan(base.reached);
        const auto count = std::min(edges.size(), GrantWindow::intersection_lookahead);
        group.stops.push_back({std::span(r.nodes).subspan(base.reached, count + 1),
            {row.at("rank"), row.at("wait_ms")}, {}, true, false, edges.first(count), 0,
            count == edges.size(), r.robot});
    }
    group.index();
    std::vector<PassageTiming> bids;
    for (std::size_t i = 0; i < wanted.size(); ++i) {
        const auto& s = group.stops[i];
        bids.push_back({sample.window.remaining_time(s.edges.first(s.first_common), {0, 1}),
                        sample.window.remaining_time(s.edges.subspan(s.first_common), {0, 1}), s.rank,
                        s.ends_step && group.safe(sample.graph, snapshot, i, s.edges.size()), PassageCredit{1, rows.at(i).at("passed_robots")}});
    }
    return std::tuple{std::move(wanted), std::move(group), std::move(bids)};
}

TEST_CASE("B31 weighs the confirmed approach behind the opposing group",
          "[departure-queue][traffic-pass][decision-replay]") {
    Sample sample("B31");
    const auto snapshot = sample.snapshot();
    const auto& frame = sample.frame;
    const auto& rows = frame.at("members");
    auto [wanted, group, bids] = read_queue(sample, snapshot);
    const auto safe = [&](std::size_t i, std::size_t n) {
        return group.safe(sample.graph, snapshot, i, n);
    };
    std::vector<std::size_t> order;
    const auto result = plan_opposing_passage(sample.window, bids, group.stops, safe, {},
        DepartureGeometry{sample.graph, snapshot.occupants()}, {}, &order);
    REQUIRE(result);
    REQUIRE(result->member == 0);
    REQUIRE(result->edges == 10);
    const DepartureGeometry scene{sample.graph, snapshot.occupants()};
    routing::Router router(sample.graph, sample.map.at("speed").get<double>());
    const DepartureChecks checks{safe, [&](std::span<const std::size_t> lengths) {
        std::vector<ProtectedRoute> trials;
        for (std::size_t i = 0; i < lengths.size(); ++i)
            if (lengths[i]) trials.push_back(group.prefix(snapshot, i, lengths[i]));
        return !joint_base_issue(sample.graph, router, snapshot.occupants(), sample.manager.routes(), trials, {});
    }};
    const auto compare = [&] {
        return compare_departures(sample.window, scene, bids, group.stops, *result, order, checks);
    };
    auto options = compare();
    REQUIRE(options);
    const auto& expected = frame.at("expected");
    CHECK(options->current.order == expected.at("current").at("order").get<std::vector<std::size_t>>());
    CHECK(options->current.last_exit == expected.at("current").at("last_exit_ms"));
    CHECK(options->current.total_wait == expected.at("current").at("total_wait_ms"));
    REQUIRE_FALSE(options->shorter);
    CHECK(options->usable_stops == 0);
    REQUIRE(options->other_first.size() == 3);
    for (std::size_t i = 0; i < options->other_first.size(); ++i) {
        const auto& other = options->other_first[i];
        const auto& saved = expected.at("other_first").at(i);
        CHECK(other.order == saved.at("order").get<std::vector<std::size_t>>());
        CHECK(other.total_wait == saved.at("total_wait_ms"));
        CHECK(other.last_exit == saved.at("last_exit_ms"));
    }

    // Кадр 1598 содержит маршрут №4 до выдачи. Кадры 1658 и 1661
    // содержат резерв и подтверждение ревизии 4 в проходе 393.
    auto route = frame.at("follower").get<ProtectedRoute>();
    const auto& base = snapshot.base(route.robot);
    auto observation = replay::read_motion(frame, base);
    QueueRequest request{base, route, observation, frame.at("revision"), [](auto) { return true; }};
    const auto approach = [&]() {
        return queue_approach(sample.window, scene, snapshot.held(), group.stops, 1, request);
    };
    const auto peer = approach();
    REQUIRE(peer);
    REQUIRE(sample.graph.nodes[peer->path.nodes.front()].id == "n030");
    REQUIRE(sample.graph.nodes[peer->path.nodes.back()].id == "n082");
    const auto select = [&](std::span<const QueueApproach> following) {
        auto comparison = compare();
        REQUIRE(comparison);
        choose_departure(sample.window, scene, group.stops, bids, *result, checks, following, *comparison);
        return *comparison;
    };
    const std::span following{&*peer, 1};
    const auto projected = select(following);
    CHECK(peer->available_ms == 13419);
    CHECK(projected.current.total_wait == 242288);
    CHECK(projected.chosen().total_wait == 215900);
    CHECK(projected.chosen().last_exit == 128455);
    CHECK(projected.chosen().initial_edges == std::vector<std::size_t>{0,10,0,0});
    sample.trace.comparison(rows.at(1).at("mission"), projected);
    REQUIRE(sample.events.size() == 1);
    CHECK(sample.events.front().at("choice") == "other_first");
    CHECK(sample.events.front().at("current").at("following_wait_ms") == 53056);
    CHECK(sample.events.front().at("selected") == json::array({1,3,0,2}));
    CHECK(projected.choice == DepartureComparison::Choice::OtherFirst);
    CHECK(projected.chosen().order == std::vector<std::size_t>{1,3,0,2});
    CHECK(projected.chosen().last_exit == projected.current.last_exit);
    CHECK(projected.chosen().total_wait < projected.current.total_wait);
    CHECK(projected.chosen().following_wait == 0);
    CHECK(projected.current.following_wait > 0);
    CHECK(snapshot.base(route.robot) == base);
    const auto& original = group.stops[0];
    REQUIRE(sample.graph.nodes[original.nodes[7]].id == "n044");
    CHECK_FALSE(GrantWindow::opposing_stop_allowed(7, original.edges.size(), false,
        [&](auto e) { return original.shared[e]; }));
    CHECK(select({}).choice == DepartureComparison::Choice::Current);

    SECTION("only the chosen first robot gets a base proposal") {
        const auto i = projected.chosen().order.front();
        const auto& r = group.stops[i];
        const auto& start = snapshot.base(std::string(r.robot));
        const auto count = projected.chosen().initial_edges[i];
        const BoundaryOrder limit{BoundaryOrder::Limit{true,count,r.shared}, true};
        const BoundaryRequest request{.issued=std::span(start.nodes).last(1), .path={r.nodes,r.edges,0},
            .clear=count, .order=limit, .waiting_for_release=true, .at_boundary=true};
        const auto boundary = choose_boundary(sample.window, request, {
            .can_wait=[](auto) { return true; }, .parking=[&](auto n) { return safe(i, n); },
            .opposing=[&](auto e) { return r.shared[e]; }, .ready=[] { return true; }});
        REQUIRE(boundary.edges == 10);
        REQUIRE(sample.graph.nodes[r.nodes[boundary.edges]].id == "n058");
        const auto trial = group.prefix(snapshot, i, boundary.edges);
        CHECK(snapshot.base(std::string(r.robot)) == start);
        CHECK_FALSE(FixedRouteGate{}.check(sample.graph, scene.fleet, snapshot.held(), route).granted);
        CHECK(FixedRouteGate{}.check(sample.graph, scene.fleet, snapshot.held(), trial).granted);
    }
    SECTION("a new restriction cancels the proposed first grant") {
        auto changed = checks;
        changed.together = [](auto lengths) { return lengths[1] == 0; };
        choose_departure(sample.window, scene, group.stops, bids, *result, changed, following, *options);
        CHECK(options->choice == DepartureComparison::Choice::Current);
    }
    SECTION("late follower cannot change the first grant") {
        auto late = *peer;
        late.available_ms = projected.current.last_exit;
        CHECK(select({&late, 1}).choice == DepartureComparison::Choice::Current);
    }
    SECTION("no estimate after pause, loss of confirmation, route change or blocked exit") {
        const auto original = observation;
        observation.progress.reset();
        CHECK_FALSE(approach());
        observation = original;
        observation.fresh = false;
        CHECK_FALSE(approach());
        observation = original;
        ++request.revision;
        CHECK_FALSE(approach());
        --request.revision;
        --observation.confirmed_exit_edges;
        CHECK_FALSE(approach());
        observation = original;
        request.can_hold = [](auto) { return false; };
        CHECK_FALSE(approach());
        request.can_hold = [](auto) { return true; };
        route.key += "/other";
        CHECK_FALSE(approach());
    }
    SECTION("a third body at the exit invalidates the forecast") {
        auto occupants = frame.at("occupants").get<std::vector<TrafficOccupant>>();
        occupants.push_back({"parked",sample.graph.map_id,"n082",true,false,0.55});
        REQUIRE_FALSE(queue_approach(sample.window, {sample.graph, occupants},
            snapshot.held(), group.stops, 1, request));
    }
    SECTION("priority and a previous concession protect the first robot") {
        bids[0].credit->priority++;
        CHECK(select(following).choice == DepartureComparison::Choice::Current);
        bids[0].credit->priority--;
        ++bids[0].credit->passed;
        CHECK(select(following).choice == DepartureComparison::Choice::Current);
    }
}

TEST_CASE("B19-B22 replay the first group from the snapshot before reservation",
          "[group-snapshot][traffic-pass][decision-replay][base-boundary][grant-queue]") {
    const auto run = GENERATE("B19", "B20", "B21", "B22");
    CAPTURE(run);
    Sample sample(run);
    const auto snapshot = sample.snapshot();
    PassReservations work(snapshot);
    const auto& frame = sample.frame;
    const auto& rows = frame.at("members");
    auto [wanted, group, bids] = read_queue(sample, snapshot);
    const auto safe = [&](std::size_t i, std::size_t n) {
        return group.safe(sample.graph, snapshot, i, n);
    };
    std::vector<std::size_t> order;
    const auto result = plan_opposing_passage(sample.window, bids, group.stops, safe, {},
        DepartureGeometry{sample.graph, snapshot.occupants()}, {}, &order);
    REQUIRE(result);
    std::vector<std::string> keys;
    for (auto i : order) keys.push_back(wanted.at(i).key);
    REQUIRE(keys == frame.at("planned").get<std::vector<std::string>>());
    REQUIRE(result->member == order.front());
    const auto lead = result->member;
    constexpr std::array<std::size_t, 4> exits{10, 10, 7, 7};
    const TimedDetourPlanner planner(sample.graph, sample.map.at("speed").get<double>());
    for (std::size_t i = 0; i < wanted.size(); ++i) {
        const auto& s = group.stops[i];
        const auto& expected = frame.at("expected").at(i);
        CAPTURE(i);
        CHECK(result->checked_edges[i] == exits[i]);
        CHECK(safe(i, exits[i]));
        const auto& waits = rows.at(i).at("can_wait");
        const DetourTiming timing{planner, [&](const auto& peer) {
            return replay::read_motion(rows.at(i), peer);
        }, replay::Clock::time_point{}};
        const auto gate = FixedRouteGate{}.plan_extension(sample.graph, snapshot.occupants(),
            snapshot.held(), wanted[i], [&](std::uint32_t v) { return waits.at(std::to_string(v)).get<bool>(); },
            nullptr, &timing, false, &sample.window);
        CHECK(gate.granted == expected.at("gate"));
        CHECK(gate.released_nodes == expected.at("free"));
        if (expected.contains("before")) {
            CHECK(gate.blocking_robot == expected.at("before").at("owner").get<std::string>());
            CHECK(gate.reason == expected.at("before").at("reason").get<std::string>());
        } else CHECK(gate.blocking_robot.empty());
        const auto cap = i == lead ? result->edges : approach_limit(s, group.stops[lead], result->edges);
        CHECK(cap == expected.at("limit"));
        // Берём предел из вычисленной очереди. У №3 он равен одному ребру,
        // но ждать в этой точке нельзя. Проверяем тот же расчёт, что в MissionRunner.
        const auto base = snapshot.base(wanted[i].robot);
        const auto nodes = std::span(wanted[i].nodes).subspan(base.edges.size());
        const auto edges = std::span(wanted[i].edges).subspan(base.edges.size());
        const auto common = i == lead ? result->shared : GrantWindow::PassageEdges{};
        const BoundaryOrder limit{BoundaryOrder::Limit{i == lead,cap,common},
                                  common.any() || sample.window.is_junction(nodes[1])};
        const auto clear = limit.checked_edges(base.nodes.size(),gate.released_nodes-base.nodes.size(),
                                                gate.free_nodes,gate.detour.has_value());
        const BoundaryRequest request{.issued=std::span(base.nodes).subspan(base.reached),
            .path={nodes,edges,0}, .clear=clear, .order=limit,
            .waiting_for_release=true, .at_boundary=true};
        const auto boundary = choose_boundary(sample.window,request,{
            .can_wait=[&](std::uint32_t node) { return waits.at(std::to_string(node)).get<bool>(); },
            .parking=[&](auto end) { return safe(i,end); },
            .opposing=[&](auto edge) { return edge < s.shared.size() && s.shared[edge]; },
            .following=[](auto) { return false; },
            .ready=[] { return true; }});
        CHECK(boundary.edges == expected.at("window"));
        CHECK(boundary.edges <= cap);
        CHECK(boundary.shared == common);
        CHECK(snapshot.base(wanted[i].robot) == base);
    }

    const auto before = snapshot.base(wanted[lead].robot);
    const auto previous = progress(before, wanted[lead].nodes.size(), rows.at(lead).at("revision"));
    const auto id = rows.at(lead).at("mission").get<std::string>();
    auto grant = BaseGrant::extend(id, 1, previous, group.prefix(snapshot, lead, result->edges));
    sample.trace.group(id, group.stops, *result, order, false);
    const auto compared = compare_departures(sample.window, {sample.graph, snapshot.occupants()}, bids,
        group.stops, *result, order, {safe, [](auto) { return true; }});
    REQUIRE(compared);
    sample.trace.comparison(id, *compared);
    sample.trace.ranked(id, grant.route, {}, 0, 0);
    const BaseApplication application{sample.manager, &work};
    const auto issued = sample.trace.attempt(grant, sample.manager, [&](auto&) {
        return application.apply(grant, previous, 0, {GrantKind::Extension}, allowed);
    });
    REQUIRE(issued);
    REQUIRE(work.count() == 1);
    CHECK(issued->route == work.base(before.robot));
    CHECK(snapshot.base(before.robot) == before);
    CHECK(issued->route.nodes.size() == before.nodes.size() + 10);
    CHECK(work.changes_since(0).front().first == before.nodes.size());
    REQUIRE(sample.events.size() == 5);
    CHECK(sample.events.at(0).at("type") == "group");
    CHECK(sample.events.at(0).at("order") == json(order));
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const auto& member = sample.events.at(0).at("members").at(i);
        CHECK(member.at("checked_edges") == exits[i]);
        CHECK(member.at("edges") == json(group.stops[i].edges));
    }
    const auto& comparison = sample.events.at(1);
    REQUIRE(comparison.at("type") == "comparison");
    const auto& current = comparison.at("current");
    CHECK(current.at("order") == json(order));
    CHECK(current.at("last_exit_ms") == 128455);
    CHECK(current.at("total_wait_ms") == 189232);
    CHECK(current.at("wait_ms") == json::array({0, 56623, 101283, 31326}));
    CHECK(comparison.at("shorter").is_null());
    CHECK(comparison.at("usable_stops") == 0);
    const auto& alternatives = comparison.at("other_first");
    REQUIRE(alternatives.size() == 3);
    // В порядке участников исходного снимка идут №1, №2, №3 и №6.
    constexpr std::array<PassageScore, 4> expected{{
        {128455, 189232}, {128455, 215900}, {131864, 178465}, {131864, 168715}}};
    for (const auto& option : alternatives) {
        const auto i = option.at("order").at(0).get<std::size_t>();
        CHECK(option.at("last_exit_ms") == expected.at(i).first);
        CHECK(option.at("total_wait_ms") == expected.at(i).second);
    }
    // Обратный порядок не превращает n044 в безопасную стоянку.
    auto other = *result;
    other.member = 1;
    other.edges = exits.at(1);
    constexpr std::array<std::size_t, 4> reverse{1, 3, 0, 2};
    const auto second = compare_departures(sample.window, {sample.graph, snapshot.occupants()},
        bids, group.stops, other, reverse, {[](auto, auto) { return true; }, [](auto) { return true; }});
    REQUIRE(second);
    CHECK_FALSE(second->shorter);
    CHECK(second->usable_stops == 0);
    CHECK(second->current.total_wait == 215900);
    CHECK_FALSE(compare_departures(sample.window, {sample.graph, snapshot.occupants()},
        bids, group.stops, *result, {}, {}));
    CHECK(sample.events.at(2).at("type") == "ranked");
    CHECK(sample.events.at(3).at("type") == "proposal");
    CHECK(sample.events.at(4).at("type") == "reserved");
    CHECK(sample.events.at(4).at("held") == json(work.base(before.robot)));
    sample.check_order(before, frame.at("reserved"));
    const auto& confirmed = frame.at("confirmed");
    const auto& sent = frame.at("reserved");
    CHECK(confirmed.at("order") == sent.at("order"));
    CHECK(confirmed.at("revision") == sent.at("revision"));
    CHECK(confirmed.at("sequence") == 2 * before.reached);
    CHECK(confirmed.at("anchor") == sent.at("released").front());
    const auto released = sent.at("released").get<std::vector<std::string>>();
    CHECK(std::ranges::equal(confirmed.at("nodes").get<std::vector<std::string>>(), std::span(released).subspan(1)));
    // После резерва №1 все три соседа теряют разные участки. Старый снимок не меняется.
    const grant_queue::Review ordinary{};
    const grant_queue::Review ordered{.order_sensitive = true};
    for (std::size_t i = 0; i < wanted.size(); ++i) {
        if (i == lead) continue;
        const auto& route = wanted[i];
        const auto& after = frame.at("expected").at(i).at("after");
        CAPTURE(i, after.at("line"));
        CHECK(ordinary.select(work.count() != 0, {}, work.changes_since(0), route) == grant_queue::Check::Route);
        CHECK(ordered.select(work.count() != 0, {}, work.changes_since(0), route) == grant_queue::Check::Replan);
        const auto blocked = FixedRouteGate{}.plan_extension(sample.graph, snapshot.occupants(),
            work.held(), route, [](auto) { return false; }, nullptr, nullptr, false, &sample.window);
        CHECK_FALSE(blocked.granted);
        CHECK(blocked.blocking_robot == after.at("owner").get<std::string>());
        CHECK(blocked.reason == after.at("reason").get<std::string>());
        CHECK(work.base(route.robot) == snapshot.base(route.robot));
    }
}

// Для №8 в этом проходе нет своего кадра. Маршруты №2 и №8 взяты из
// предыдущих order (382 и 406). Сначала проверяем геометрию, затем выдачу.
struct Approach {
    Sample sample{"A"};
    TrafficSnapshot snapshot = sample.snapshot();
    const json& row = sample.frame.at("review");
    const json& peers = sample.frame.at("peers");
    const json& expected = sample.frame.at("expected");
    routing::Route detour;
    std::vector<std::vector<std::uint32_t>> nodes, edges;
    std::vector<std::string> robots;
    Group group;

    explicit Approach(GrantRank peer_rank = {1, 0}) {
        const auto& route = sample.frame.at("detour");
        detour = {route.at("nodes"), route.at("edges"), route.at("seconds")};
        nodes.push_back(detour.nodes);
        edges.push_back(detour.edges);
        robots.push_back(row.at("wanted").at("robot"));
        for (const auto& peer : peers) {
            nodes.push_back(peer.at("nodes").get<std::vector<std::uint32_t>>());
            edges.push_back(peer.at("edges").get<std::vector<std::uint32_t>>());
            robots.push_back(peer.at("robot"));
        }
        for (std::size_t i = 0; i < robots.size(); ++i) {
            const auto& base = snapshot.base(robots[i]);
            const auto rank = i == 0 ? GrantRank{row.at("rank"), row.at("wait_ms")} : peer_rank;
            group.stops.push_back({nodes[i], rank, {}, base.reached == base.edges.size(),
                                   false, edges[i], 0, true, robots[i]});
        }
        group.index();
    }

    PassageExit choose() const {
        const auto exit = plan_opposing_passage(sample.window, {}, group.stops, [&](auto i, auto end) {
            return group.outside(i, end) && FixedRouteGate{}.check(sample.graph, snapshot.occupants(),
                snapshot.held(), group.prefix(snapshot, i, end)).granted;
        });
        REQUIRE(exit);
        return *exit;
    }

    bool can_wait(std::uint32_t node) const {
        return sample.frame.at("can_wait").at(std::to_string(node)).get<bool>();
    }

    std::size_t approach(const PassageExit& exit) const {
        const auto& s = group.stops.front();
        const auto cap = approach_limit(s, group.stops.at(exit.member), exit.edges);
        CHECK(cap == expected.at("gate"));
        const auto& current = snapshot.base(robots.front());
        const auto end = sample.window.junction_end(std::span(current.nodes).subspan(current.reached),
            s.nodes, s.edges.size(), true, [&](auto i) {
                return i <= cap && can_wait(s.nodes[i]) && group.outside(0, i);
            });
        REQUIRE(end);
        CHECK(*end == expected.at("window"));
        return *end;
    }
};

TEST_CASE("A selects the exit independently of missing peer wait times", "[traffic-pass][decision-replay]") {
    // В журнале нет точного времени ожидания №8. Проверяем оба порядка рангов.
    const auto score = GENERATE(0u, 2u);
    Approach a({score, 0});
    const auto first = a.choose();
    const auto proposed = a.group.prefix(a.snapshot, first.member, first.edges);
    a.sample.trace.group(a.row.at("mission"), a.group.stops, first, {}, false);
    REQUIRE(a.sample.events.size() == 1);
    const auto& result = a.sample.events.front();
    CHECK(result.at("first") == first.member);
    CHECK(result.at("members").at(first.member).at("rank") == score);
    CHECK(result.at("members").at(first.member).at("nodes") == json(a.nodes.at(first.member)));
    CHECK(json(proposed) == a.expected.at("between"));
    CHECK(a.approach(first) == 2);
}

TEST_CASE("A checks the approach against the actual earlier reservation", "[traffic-pass][decision-replay][first-passage][grant-queue]") {
    Approach a;
    const auto& graph = a.sample.graph;
    auto& manager = a.sample.manager;
    auto& trace = a.sample.trace;
    const auto& events = a.sample.events;
    const auto first = a.choose();
    const auto leader = a.snapshot.base(a.robots.at(first.member));
    const auto current = a.snapshot.base(a.robots.front());
    const auto after = leader.key.substr(0, leader.key.find('/'));
    const auto mission = a.row.at("mission").get<std::string>();
    const auto count = a.approach(first);
    const auto& input = a.peers.at(first.member - 1);
    const auto p = progress(leader, leader.edges.size() + input.at("nodes").size(), input.at("revision"));
    auto offered = first.edges;
    unsigned attempt = 0;
    bool closed = false;
    SECTION("recorded pass") {}
    SECTION("synthetic: admission shortens the proposed extension before reservation") { ++offered; }
    SECTION("synthetic: an obsolete attempt cannot change the base") { ++attempt; }
    SECTION("synthetic: a new reservation closes the approach") { closed = true; }

    if (closed) {
        // Третий робот пока стоит в n084. Его выезд получит резерв после №8.
        const auto edge = graph.edge_index.at("n084_n017");
        const auto& road = graph.edges.at(edge);
        REQUIRE(road.to == a.detour.nodes.at(count));
        manager.restore_missing({"other", "other/0/s0", graph.map_id, graph.version, {road.from}, {}});
    }

    const auto initial = a.sample.snapshot();
    PassReservations work(initial);
    // Выбор берём из расчёта группы. Номер победителя не подставляем.
    const passage::Group options{.peer = first.member != 0, .detour_exit = first.member == 0,
                                  .merge_ready = false};
    const auto lead = options.select(PassReservations::limit - work.count());
    REQUIRE(lead == passage::Lead::Peer);
    auto grant = BaseGrant::extend(after, 1, p, a.group.prefix(initial, first.member, offered));
    const auto proposal = grant.route;
    const BaseApplication application{manager, &work};
    const auto issued = trace.attempt(grant, manager, [&](auto&) {
        return application.apply(grant, p, attempt, {GrantKind::Extension}, [&] {
            if (offered > first.edges) grant.limit(leader.nodes.size() + first.edges);
            return allowed();
        });
    });
    const bool applied = issued.has_value();
    REQUIRE(events.size() == 2);
    CHECK(events[0].at("type") == "proposal");
    CHECK(events[0].at("route") == json(proposal));
    CHECK(events[0].at("before") == json(leader));
    REQUIRE(applied == (attempt == 0));
    const auto reply = applied ? passage::Reply::Reserved : passage::Reply::Refused;
    const auto follow = passage::after_group(lead, reply, count != 0);
    if (!applied) {
        // Отказ не даёт разрешения. Зависимого подъезда в этом случае нет.
        CHECK(follow == passage::Next::Compare);
        CHECK(events[1].at("type") == "refused");
        CHECK_FALSE(events[1].contains("revision"));
        CHECK(events[1].at("held") == json(leader));
        CHECK(manager.routes().at(leader.robot) == leader);
        CHECK(manager.commands().empty());
        CHECK(work.count() == 0);
        CHECK(work.held() == initial.held());
        return;
    }
    REQUIRE(events[1].at("type") == "reserved");
    REQUIRE(follow == passage::Next::CheckApproach);
    REQUIRE(events[1].at("held") == a.expected.at("between"));
    CHECK(events[1].at("revision") == 1);
    REQUIRE(a.snapshot.base(leader.robot) == leader);
    REQUIRE(work.count() == 1);
    CHECK(issued->command.request().revision() == 1);
    CHECK(issued->route == manager.routes().at(leader.robot));
    CHECK(issued->route.nodes.size() == leader.nodes.size() + first.edges);
    CHECK(initial.base(leader.robot) == leader);
    if (offered > first.edges) CHECK(issued->route.nodes.size() < proposal.nodes.size());
    a.sample.check_order(leader, a.expected.at("reserved").at(0));
    // Проезд №8 уже защищён до n042, даже пока команда ждёт отправки.
    // Разрешим остановку в любой точке и проверим именно конфликт резервов у n019.
    const auto shared = approach_limit(a.group.stops.front(), a.group.stops.at(first.member), first.edges) + 1;
    REQUIRE(graph.nodes.at(a.detour.nodes.at(shared)).id == "n019");
    CHECK_FALSE(FixedRouteGate{}.detour_approach_clear(graph, initial.occupants(), work.held(),
        current, a.detour, shared, [](auto) { return true; }));
    if (closed) {
        // Между двумя решениями в том же проходе другой робот получил путь n084 → n017.
        auto other = initial.base("other");
        const auto old = progress(other, 2, 0);
        const auto edge = graph.edge_index.at("n084_n017");
        other.edges.push_back(edge);
        other.nodes.push_back(graph.edges.at(edge).to);
        auto extra = BaseGrant::extend("other", 0, old, std::move(other));
        REQUIRE(application.apply(extra, old, 0, {GrantKind::Extension}, allowed));
        CHECK(initial.base("other").edges.empty());
        CHECK(work.base("other").edges.size() == 1);
    }
    // До State первого робота второй может получить только совместимый подъезд.
    const auto state = progress(current, a.row.at("wanted").at("nodes").size(), a.row.at("revision"));
    auto next = BaseGrant::detour(mission, 1, state, graph, current, a.detour, count);
    REQUIRE(next);
    trace.ranked(mission, next->route, after, 0, work.count());
    const grant_queue::Review review{.dependent = !after.empty()};
    REQUIRE(review.select(work.count() != 0, {}, work.changes_since(0), next->route) == grant_queue::Check::Approach);
    const bool clear = FixedRouteGate{}.detour_approach_clear(graph, initial.occupants(),
        work.held(), current, a.detour, count, [&](auto node) { return a.can_wait(node); });
    trace.approach(mission, after, work.held(), clear);
    REQUIRE(events.size() == 4);
    CHECK(events[2].at("after").get<std::string>() == after);
    CHECK(events[3].at("held") == json(work.held()));
    CHECK(events[3].at("clear") == !closed);
    REQUIRE(clear == !closed);
    if (!clear) {
        CHECK(work.count() == 2);
        CHECK(manager.commands().size() == 2);
        CHECK(manager.routes().at(current.robot) == current);
        return;
    }
    const auto second = trace.attempt(*next, manager, [&](auto&) {
        return application.apply(*next, state, 0, {GrantKind::Detour}, allowed);
    });
    REQUIRE(second);
    CHECK(work.count() == 2);
    CHECK(second->route == work.base(current.robot));
    CHECK(second->route == manager.routes().at(current.robot));
    CHECK(initial.base(current.robot) == current);
    CHECK(issued->route == work.base(leader.robot));
    a.sample.check_order(current, a.expected.at("reserved").at(1));
    REQUIRE(events.size() == 6);
    const std::array names{"proposal", "reserved", "ranked", "approach", "proposal", "reserved"};
    for (std::size_t i = 0; i < names.size(); ++i) {
        CHECK(events[i].at("pass") == 1);
        CHECK(events[i].at("event") == i + 1);
        CHECK(events[i].at("type") == names[i]);
        CHECK(events[i].at("mission").get<std::string>() == (i < 2 ? after : mission));
    }
    CHECK(events[4].at("detour") == true);
    CHECK(events[5].at("revision") == 6);
    // Оба order присутствуют в MQTT до первого из двух подтверждений.
    const auto& orders = a.expected.at("reserved");
    for (const auto& state_row : a.expected.at("states")) {
        CHECK(state_row.at("line") > orders.at(1).at("line"));
        CHECK(std::ranges::any_of(orders, [&](const json& o) {
            return o.at("order") == state_row.at("order") && o.at("revision") == state_row.at("revision");
        }));
    }
    CHECK(manager.commands().at(after).state() == ExtensionCommand::State::DispatchPending);
}

TEST_CASE("First passage keeps the last slot for a single grant", "[first-passage]") {
    using namespace traffic::passage;
    const passage::Group merge{.peer=false, .detour_exit=true, .merge_ready=true};
    CHECK(merge.select(2) == Lead::Merge);
    CHECK(merge.select(1) == Lead::Detour);
    CHECK(merge.select(0) == Lead::Ordinary);
    CHECK(after_group(Lead::Merge, Reply::Reserved, true) == Next::CheckMerge);
    CHECK(after_group(Lead::Merge, Reply::Refused, true) == Next::Finished);
    CHECK(after_group(Lead::Detour, Reply::Refused, true) == Next::Finished);
    CHECK(after_group(Lead::Peer, Reply::Reserved, false) == Next::Finished);
    CHECK(after_group(Lead::Peer, Reply::Deferred, true) == Next::Finished);
    CHECK(after_group(Lead::Ordinary, Reply::Refused, false) == Next::Compare);
    CHECK(passage::Group{true, false, false}.select(1) == Lead::Peer);
    CHECK(passage::Group{false, false, true}.select(2) == Lead::Ordinary);
}

TEST_CASE("Only the accepted intersection order permits a following merge", "[first-passage]") {
    using passage::Reply;
    for (bool merge : {false,true}) {
        CHECK_FALSE(passage::yields_to(Reply::Refused, merge));
        CHECK(passage::yields_to(Reply::Reserved, merge));
        CHECK(passage::yields_to(Reply::Deferred, merge) == !merge);
    }
    const auto end = GrantWindow::intersection_lookahead;
    CHECK(passage::scan_edges(end, false) == end);
    CHECK(passage::scan_edges(end + 1, false) == 0);
    CHECK(passage::scan_edges(end + 1, true) == end);
}

TEST_CASE("A distinguishes no crossing from waiting at the current base", "[first-passage]") {
    Approach a;
    const auto& path = a.group.stops.front().nodes;
    const auto exit = a.choose();
    const auto leader = a.group.stops.at(exit.member).nodes.first(exit.edges + 1);
    const auto cap = passage::approach_limit(path, leader);
    REQUIRE(cap);
    CHECK(*cap == a.expected.at("gate"));
    CHECK_FALSE(passage::approach_limit(path.first(*cap + 1), leader));
    CHECK(passage::approach_limit(path.subspan(*cap), leader) == 0);
    CHECK(passage::approach_limit(path.subspan(*cap + 1), leader) == 0);
}

TEST_CASE("A checks the waiting point and the opposing edge before a merge", "[first-passage]") {
    Approach a;
    const auto path = a.group.stops.front().nodes;
    const auto& window = a.sample.window;
    const auto yes = [](auto) { return true; };
    const auto no = [](auto) { return false; };
    passage::Approach approach{window, path.first(1), path, path.size()-1, no, yes, yes, yes};
    CHECK_FALSE(approach.stop_before(0, false));
    CHECK_FALSE(approach.stop_before(path.size(), true));
    CHECK(approach.stop_before(1, false) == 0);
    approach.can_stop = no;
    CHECK_FALSE(approach.stop_before(2, false));
    approach.can_stop = [](auto i) { return i == 0; };
    CHECK(approach.stop_before(2, false) == 0);
    CHECK(approach.stop_before(2, true) == 1);
    approach.opposing = [](auto i) { return i == 0; };
    CHECK(approach.stop_before(2, true) == 0);
    approach.can_stage = no;
    CHECK_FALSE(approach.stop_before(2, true));
}

TEST_CASE("Trace selection, failures and pass numbering cannot control admission", "[traffic-pass]") {
    replay::PassTrace trace;
    BaseManager manager;
    BaseGrant grant;
    grant.request.set_mission_id("a");
    std::vector<json> rows;
    auto write = [&](const std::string& line) { rows.push_back(json::parse(line)); };
    unsigned calls = 0;
    auto refuse = [&](auto& reason) { ++calls; reason = replay::BaseCheck::Departure; return false; };
    trace.configure("", write);
    CHECK_FALSE(trace.attempt(grant, manager, refuse));
    trace.configure("b,c", write);
    CHECK_FALSE(trace.attempt(grant, manager, refuse));
    CHECK(rows.empty());
    trace.configure("a,b", write);
    for (unsigned i : {1, 2}) {
        trace.begin();
        CHECK_FALSE(trace.attempt(grant, manager, refuse));
        CHECK(rows.back().at("pass") == i);
        CHECK(rows.back().at("event") == 2);
        CHECK(rows.back().at("reason") == "departure");
        CHECK_FALSE(rows.back().contains("revision"));
    }
    trace.configure("a", [](const auto&) { throw std::runtime_error("diagnostic failed"); });
    CHECK_FALSE(trace.attempt(grant, manager, refuse));
    CHECK_FALSE(trace.selected("a"));
    CHECK(calls == 5);
    unsigned writes = 0;
    trace.configure("a", [&](const auto&) {
        if (++writes == 2) throw std::runtime_error("outcome write failed");
    });
    CHECK_FALSE(trace.attempt(grant, manager, refuse));
    CHECK(writes == 2);
    CHECK(calls == 6);
    CHECK_FALSE(trace.selected("a"));
    trace.configure("a", write);
    CHECK_THROWS_AS(trace.attempt(grant, manager, [](auto&) -> bool {
        throw std::logic_error("admission failed");
    }), std::logic_error);
}

} // namespace
