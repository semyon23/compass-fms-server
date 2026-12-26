#include "missions/FollowingReview.hpp"
#include "missions/QueueWait.hpp"
#include "traffic/QueueRoute.hpp"
#include "traffic/TrafficPassages.hpp"
#include "unit_tests/ReplayScene.hpp"

#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using nlohmann::json;

const auto fixtures = std::filesystem::path(__FILE__).parent_path() / "fixtures";

const json& archive() {
    static const auto data = json::parse(std::ifstream(fixtures / "queue_route_b32.json"));
    return data;
}

const json& b33() {
    static const auto data = json::parse(std::ifstream(fixtures / "queue_route_b33.json"));
    return data;
}

struct Frame {
    Graph graph;
    DepartureOrder order{.map=graph.map_id, .version=graph.version, .checked_exits=true};
    std::vector<ProtectedRoute> held, paths, waiting;
    std::vector<TrafficOccupant> fleet;
    ProtectedRoute wanted;
    routing::Route via;
    DetourObservation motion;
    TrafficPassages claims;
    std::size_t free{};

    explicit Frame(std::size_t index, const json& data = archive())
        : graph(replay::read_map(json::parse(std::ifstream(
              fixtures / data.at("mapFile").get<std::string>())).at("map"))) {
        const auto& row = data.at("samples").at(index);
        for (const auto& member : data.at("sequence"))
            order.sequence.push_back({member.at("robot"),member.at("key"),member.at("anchor"),member.at("edges")});
        order.revision = data.at("revision");
        row.at("held").get_to(held);
        row.at("paths").get_to(paths);
        row.at("occupants").get_to(fleet);
        const auto it = std::ranges::find(held, order.sequence.front().robot, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        motion = replay::read_motion(row, *it);
        REQUIRE(row.at("link").at("key") == it->key);
        REQUIRE(row.at("link").at("state") == "moving");
        REQUIRE(row.at("link").at("revision") == order.revision);
        REQUIRE(row.at("link").at("direction") == "other");
        free = row.at("link").at("free_edges");
        row.at("detour").at("nodes").get_to(via.nodes);
        row.at("detour").at("edges").get_to(via.edges);
        row.at("detour").at("seconds").get_to(via.seconds);
        for (const auto& path : paths) {
            const auto& base = *std::ranges::find(held, path.robot, &ProtectedRoute::robot);
            if (path.robot == row.at("self").get<std::string>()) wanted = path;
            if (path.reached == base.edges.size()) waiting.push_back(path);
            for (auto i = path.reached; i < path.nodes.size(); ++i)
                claims.add(graph.map_id, graph.nodes.at(path.nodes[i]).id, path.robot,
                    i < base.nodes.size() ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
        }
    }

    bool can_hold(std::size_t offset) const {
        return claims.can_wait(graph.map_id, graph.nodes.at(wanted.nodes.at(wanted.reached + offset)).id, wanted.robot);
    }

    auto compare() const {
        const GrantWindow window{graph, 1.};
        return QueueRoute{graph,window,fleet,held,order,motion,waiting}.compare(
            wanted, via, free, [&](auto i) { return can_hold(i); });
    }
};
}

TEST_CASE("Charge only the extra delay for the same robot and still require a better group result",
          "[queue-route][queue-cost]") {
    using Estimate = QueueRoute::Estimate;
    const Estimate direct{{40000, 20000}, 12000};
    const Estimate detour{{45000, 21000}, 5000};
    CHECK(direct.extra_delay(detour) == 7000);
    CHECK(direct.beats(detour, 7001));
    CHECK_FALSE(direct.beats(detour, 7000));
    CHECK_FALSE(direct.beats(detour, 6999));
    // Если объезд свободен, оплачиваем всё ожидание короткого пути.
    const Estimate free{{45000, 16000}, 0};
    CHECK(direct.extra_delay(free) == direct.delay);
    CHECK_FALSE(direct.beats(free, 12000));
    CHECK(direct.beats(free, 12001));

    // Время других участников служит для сравнения группы, а не для продления срока.
    const Estimate slower{{49000, 26000}, 15000};
    CHECK(direct.extra_delay(slower) == 0);
    CHECK_FALSE(direct.beats(slower, 0));
    CHECK(direct.beats(slower, 1));
    const Estimate earlier{{37000, 26000}, 15000};
    const Estimate equal{{40000, 20000}, 15000};
    CHECK_FALSE(direct.beats(earlier, 5000));
    CHECK_FALSE(direct.beats(equal, 5000));
    CHECK(direct.beats({{40000, 22000}, 15000}, 5000));
}

TEST_CASE("B32 compares a new detour with the issued departure order", "[queue-route][decision-replay]") {
    SECTION("1 stays clear of the exits for 2 and 6") {
        Frame f(0);
        REQUIRE(f.free == 0);
        REQUIRE(f.can_hold(0));
        auto choice = f.compare();
        REQUIRE(choice);
        REQUIRE(choice->wait);
        CHECK_FALSE(choice->approach);
        CHECK(choice->action == QueueRoute::Action::Wait);
        CHECK(choice->wait->delay == 24394);
        CHECK(choice->wait->group.finish == 72938);
        CHECK(choice->detour.group.finish == 76631);
        CHECK(choice->budget == 28087);
        CHECK(choice->wait->group.wait == 65105);
        CHECK(choice->detour.group.wait == 38222);
    }
    SECTION("3 cannot hold the approach of 11 or stop at the crossing for 6") {
        Frame f(1);
        CHECK(f.free == 1);
        CHECK_FALSE(f.can_hold(0));
        CHECK_FALSE(f.can_hold(1));
        auto choice = f.compare();
        REQUIRE(choice);
        CHECK_FALSE(choice->wait);
        CHECK_FALSE(choice->approach);
        CHECK(choice->action == QueueRoute::Action::Detour);
        CHECK(choice->detour.group.finish == 61407);
        CHECK(choice->budget == 19355);
    }
}

TEST_CASE("A forecast cannot replace the confirmed release of an issued base", "[queue-route]") {
    Frame f(0);
    SECTION("No confirmed progress") { f.motion.progress.reset(); }
    SECTION("Old State") { f.motion.fresh = false; }
    SECTION("Robot stopped") { f.motion.moving_order.reset(); }
    SECTION("New revision has not been acknowledged") { ++f.order.revision; }
    SECTION("Exit not covered") { --f.motion.confirmed_exit_edges; }
    SECTION("Another crossing") { f.order.sequence[1].edges.front() = 0; }
    SECTION("Route changed without departure") { f.order.sequence.back().key += "/other"; }
    SECTION("No position for a waiting robot") { f.waiting.pop_back(); }
    SECTION("Different target") { f.via.nodes.pop_back(); f.via.edges.pop_back(); }
    SECTION("Unconfirmed exits") { f.order.checked_exits = false; }
    SECTION("Unknown dimensions") { f.fleet.back().radius.reset(); }
    CHECK_FALSE(f.compare());
}

TEST_CASE("Waiting at an intermediate stop must leave the other exits free", "[queue-route]") {
    Graph graph{.map_id="floor", .version=1};
    graph.nodes = {{"L",0,6},{"X",0,0},{"G",0,-6},{"Y",6,2},{"H",-6,2},
                   {"C",-8,-4},{"P",-4,-2},{"D",8,-4},{"B",0,-20}};
    graph.edges = {{"LX",0,1,6},{"XG",1,2,6},{"YX",3,1,7},{"XH",1,4,7},
                   {"CP",5,6,4},{"PX",6,1,4},{"XD",1,7,9},{"CB",5,8,26},{"BD",8,7,26}};
    for (unsigned i=0; i<graph.nodes.size(); ++i) graph.node_index.emplace(graph.nodes[i].id,i);
    std::vector<TrafficOccupant> fleet{{"lead","floor","L",false,true,.3},
                                      {"side","floor","Y",true,true,.3},{"self","floor","C",true,true,.3}};
    const std::vector<ProtectedRoute> held{{"lead","k1","floor",1,{0,1,2},{0,1}},
                                           {"side","k2","floor",1,{3},{}},{"self","k3","floor",1,{5},{}}};
    const std::vector<ProtectedRoute> plans{{"side","k2","floor",1,{3,1,4},{2,3}},
                                            {"self","k3","floor",1,{5,6,1,7},{4,5,6}}};
    const DepartureOrder order{{{"lead","k1",0,{0,1}},{"side","k2",0,{2,3}},{"self","k3",0,{4,5,6}}},
                               "floor",1,2,1,true};
    const DetourObservation motion{.fresh=true,.progress=ForecastProgress{0,1.,0,2},
                                    .moving_order=DetourOrder{1,2},.confirmed_exit_edges=2};
    const routing::Route via{{5,8,7},{7,8}};
    const auto run = [&](bool free) {
        const GrantWindow window{graph,1.};
        return QueueRoute{graph,window,fleet,held,order,motion,plans}.compare(
            plans.back(),via,1,[&](auto offset){ return !offset || free; });
    };
    SECTION("A moving successor keeps all three options open") {
        auto prior = order;
        prior.sequence.insert(prior.sequence.begin(),DepartureOrder::Entry{"old","previous",0,{3}});
        prior.revision = 5;
        FollowingQueue::Link head{.robot="lead", .target="X", .state=FollowingQueue::State::Moving,
            .direction=FollowingQueue::Direction::Other, .occupied="L", .progress="L",
            .key="k1", .free_edges=1, .revision=2, .has_exit=true};
        auto old = head;
        old.robot = "old";
        old.key = "previous";
        old.revision = prior.revision;
        const QueueWait pending({plans.back(),via,prior,old,0,held});
        const QueueWait::Request request{plans.back(),via,order,head,0,held};
        const auto review = pending.review(request,held.front());
        REQUIRE(review.source == QueueWait::Review::Source::Successor);
        auto expected = QueueRoute::Action::Approach;
        SECTION("Free approach") {}
        SECTION("A parked robot blocks the approach") {
            fleet.push_back({"park","floor","P",true,false,.3});
            expected = QueueRoute::Action::Wait;
        }
        SECTION("The alternative becomes faster") {
            graph.edges[7].length = graph.edges[8].length = 10.;
            expected = QueueRoute::Action::Detour;
        }
        const GrantWindow window{graph,1.};
        const QueueRoute scene{graph,window,fleet,held,order,motion,plans};
        const auto choice = review.compare(request,scene,{},[](auto) { return true; });
        REQUIRE(choice);
        CHECK(choice->action == expected);
        CHECK(held.back().edges.empty());
    }
    SECTION("Two free edges of the detour do not justify bypassing an available approach") {
        const auto choice = run(true);
        REQUIRE(choice);
        REQUIRE(choice->approach);
        REQUIRE(choice->wait);
        CHECK(choice->action == QueueRoute::Action::Approach);
        CHECK(choice->advance == 1);
        CHECK(choice->budget == GroupTurn::max_wait);
        CHECK(choice->approach->group.finish <= choice->wait->group.finish);
        CHECK(held.back().edges.empty());
    }
    SECTION("The full approach must be physically clear") {
        fleet.push_back({"park","floor","P",true,false,.3});
        const auto choice = run(true);
        REQUIRE(choice);
        CHECK_FALSE(choice->approach);
        CHECK(choice->action == QueueRoute::Action::Wait);
    }
    SECTION("A claimed stop does not grant an approach") {
        const auto choice = run(false);
        REQUIRE(choice);
        CHECK_FALSE(choice->approach);
        CHECK(choice->action == QueueRoute::Action::Wait);
    }
    SECTION("The detour is faster including all other exits") {
        graph.edges[7].length = graph.edges[8].length = 10.;
        const auto choice = run(true);
        REQUIRE(choice);
        CHECK(choice->action == QueueRoute::Action::Detour);
    }
}

TEST_CASE("B32 and B33 reproduce the detours from the gate with the opposing request still present",
          "[queue-route][decision-replay]") {
    for (const auto* data : {&archive(), &b33()}) {
      for (std::size_t index = 0; index < data->at("samples").size(); ++index) {
        CAPTURE(index);
        Frame f(index,*data);
        const auto& row = data->at("samples").at(index);
        const TimedDetourPlanner planner{f.graph,1.};
        routing::Router router(f.graph,1.);
        const auto observations = [&](const ProtectedRoute& held) { return replay::read_motion(row, held); };
        const auto waiting = [&](std::uint32_t node) { return row.at("can_wait").at(std::to_string(node)).get<bool>(); };
        const auto opposing = [&](std::span<const std::uint32_t> path) {
            for (const auto& peer : row.at("ready_opposing"))
                if (std::ranges::equal(path, peer.at("path").get<std::vector<std::uint32_t>>()))
                    return peer.at("queued").get<bool>();
            throw std::logic_error("No recorded opposing request for this path");
        };
        DetourTiming timing{planner,observations,{},nullptr,opposing};
        const auto gate = FixedRouteGate{}.plan_extension(f.graph, f.fleet, f.held, f.wanted,
            waiting, &router, &timing, false, &planner.grant_window);
        REQUIRE(gate.granted);
        REQUIRE(gate.detour);
        REQUIRE(gate.detour->edges == f.via.edges);
        REQUIRE(gate.bypassed_node == f.wanted.reached + 1 + f.free);
        REQUIRE(opposing(std::span(f.wanted.nodes).subspan(f.wanted.reached)));
        const auto result = QueueRoute{f.graph,planner.grant_window,f.fleet,f.held,f.order,
            f.motion,f.waiting}.compare(f.wanted,*gate.detour,f.free,[&](auto n) { return f.can_hold(n); });
        REQUIRE(result);
        // Здесь проверяем варианты без ограничения прежним сроком.
        const auto third = f.wanted.key == f.order.sequence.back().key;
        CHECK(result->action == (third ? QueueRoute::Action::Detour : QueueRoute::Action::Wait));
      }
    }
}

TEST_CASE("Repeated queue offers consume the original deadline at a boundary", "[queue-route]") {
    using namespace std::chrono_literals;
    Frame f(0);
    FollowingReview owner;
    const auto now = FollowingReview::Tick{100s};
    CHECK(owner.limit_wait(f.wanted, now + 23s) == now + 23s);
    CHECK(owner.limit_wait(f.wanted, now + 27s) == now + 23s);
    CHECK(owner.limit_wait(f.wanted, now + 10s) == now + 10s);
    CHECK(owner.expired(f.wanted, now + 10s));
    CHECK(owner.limit_wait(f.wanted, now + 38s) == now + 10s);
    ++f.wanted.reached;
    CHECK_FALSE(owner.deadline(f.wanted));
    CHECK(owner.limit_wait(f.wanted, now + 38s) == now + 38s);
}

namespace {
template<class T>
T& member(std::vector<T>& rows, const DepartureOrder::Entry& e) {
    auto it = std::ranges::find(rows, e.robot, &T::robot);
    REQUIRE(it != rows.end());
    return *it;
}
}

TEST_CASE("B33 scores the remaining order before the first State on the new base",
          "[queue-departure][queue-route][decision-replay]") {
    Frame first(0,b33()), before(1,b33()), third(2,b33()), after(3,b33());
    const auto initial = first.compare();
    REQUIRE(initial);
    REQUIRE(initial->action == QueueRoute::Action::Wait);
    REQUIRE(initial->budget == 28087);
    const auto previous = before.compare();
    REQUIRE(previous);
    REQUIRE(previous->wait);
    CHECK(previous->wait->delay == 19633);
    const GrantWindow window{before.graph,1.};
    const QueueRoute queue{before.graph,window,before.fleet,before.held,before.order,before.motion,before.waiting};
    const auto kept = queue.compare(before.wanted,before.via,before.free,
        [&](auto n){ return before.can_hold(n); }, {18434,true});
    REQUIRE(kept);
    CHECK(kept->kept);
    CHECK(kept->available == 18434);
    CHECK(kept->action == QueueRoute::Action::Wait);

    REQUIRE_FALSE(third.can_hold(0));
    REQUIRE(third.free == 1);
    REQUIRE_FALSE(third.can_hold(1));
    const auto departure = third.compare();
    REQUIRE(departure);
    CHECK_FALSE(departure->approach);
    CHECK_FALSE(departure->wait);
    CHECK(departure->action == QueueRoute::Action::Detour);

    const auto& entry = after.order.sequence.back();
    const auto& base = member(after.held,entry);
    REQUIRE(base.key == b33().at("reservation").at("key").get<std::string>());
    REQUIRE(entry.anchor == base.reached);
    REQUIRE(base.edges.size() == entry.anchor + 2);
    REQUIRE(member(after.fleet,entry).node == "n071");
    REQUIRE(base.edges[entry.anchor] == third.via.edges.front());
    REQUIRE(base.edges[entry.anchor] != entry.edges.front());
    const auto reserved = after.held;
    const auto sequence = after.order.sequence;
    const auto next = after.compare();
    REQUIRE(next);
    REQUIRE(next->wait);
    CHECK(next->wait->group.finish == 68177);
    CHECK(next->wait->delay == 19633);
    CHECK(next->detour.group.finish == 76631);
    CHECK(next->action == QueueRoute::Action::Wait);
    CHECK(after.held == reserved);
    CHECK(after.order.sequence == sequence);
}

TEST_CASE("B33 uses only the remaining time when another robot takes a detour",
          "[queue-departure][queue-route][decision-replay]") {
    Frame before(1,b33()), after(3,b33());
    const auto& rows = b33().at("samples");
    const auto& link = rows.at(3).at("link");
    const auto left = rows.at(1).at("decision").at("left_ms").get<Time>() -
        (rows.at(3).at("at_ms").get<Time>() - rows.at(1).at("at_ms").get<Time>());
    REQUIRE(left == 18421);
    FollowingQueue::Link head{.robot=link.at("robot"), .target=link.at("target"),
        .state=FollowingQueue::State::Moving, .direction=FollowingQueue::Direction::Other,
        .occupied=link.at("occupied"), .progress=link.at("progress"), .key=link.at("key"),
        .free_edges=after.free, .revision=link.at("revision"), .has_exit=link.at("has_exit")};
    const QueueWait pending({before.wanted,before.via,before.order,head,1,before.held});
    const QueueWait::Request request{after.wanted,after.via,after.order,head,1,after.held,after.fleet};
    const auto& owner = member(after.held,after.order.sequence.front());
    REQUIRE(request.moving(owner));
    const auto review = pending.review(request,owner);
    REQUIRE(review.source == QueueWait::Review::Source::Current);
    const GrantWindow window{after.graph,1.};
    const QueueRoute scene{after.graph,window,after.fleet,after.held,after.order,after.motion,after.waiting};
    const std::array peers{ReadyPassage{member(after.waiting,after.order.sequence[1])}};
    const auto stop = [&](auto n) { return after.can_hold(n); };
    const auto choice = review.compare(request,scene,peers,stop,left);
    REQUIRE(choice);
    REQUIRE(choice->wait);
    CHECK(choice->budget == 28087);
    CHECK(choice->available == left);
    CHECK(choice->wait->delay - left == 1212);
    CHECK(choice->action == QueueRoute::Action::Detour);
    CHECK_FALSE(choice->kept);
    CHECK(choice->bypasses == std::vector<std::string>{after.order.sequence.back().key});

    for (Time available : {20000,19634,19633,19632,0,-1}) {
        CAPTURE(available);
        const auto next = review.compare(request,scene,peers,stop,available);
        REQUIRE(next);
        CHECK(next->available == std::max(Time{},available));
        CHECK(next->action == (available > 19633 ? QueueRoute::Action::Wait : QueueRoute::Action::Detour));
    }
    // Последняя встречная заявка уже уехала. Без предыдущего решения
    // одного отсутствия встречных недостаточно для создания новой очереди.
    CHECK(review.compare(request,scene,{},stop,20000));
    CHECK_FALSE(QueueWait::Review{}.compare(request,scene,{},stop,20000));
}

TEST_CASE("Only an unchanged verified bypass survives a missing speed forecast", "[queue-departure][queue-wait]") {
    using namespace std::chrono_literals;
    Frame f(3,b33());
    const auto& entry = f.order.sequence.back();
    const auto& owner = member(f.held,f.order.sequence.front());
    const auto& link = b33().at("samples").at(3).at("link");
    const FollowingQueue::Link head{.robot=owner.robot, .target=link.at("target"),
        .state=FollowingQueue::State::Moving, .direction=FollowingQueue::Direction::Other,
        .occupied=link.at("occupied"), .progress=link.at("progress"), .key=owner.key,
        .free_edges=f.free, .revision=f.order.revision, .has_exit=true};
    const QueueWait::Request request{f.wanted,f.via,f.order,head,1,f.held,f.fleet};
    const auto choice = f.compare();
    REQUIRE(choice);
    REQUIRE(choice->action == QueueRoute::Action::Wait);
    QueueWait saved(request,{},choice->bypasses);
    REQUIRE(saved.on_bypass(entry));
    CHECK_FALSE(saved.on_bypass(f.order.sequence[1]));
    CHECK_FALSE(QueueWait(request).on_bypass(entry));

    f.motion.fresh = false;
    const auto now = QueueWait::Tick{100s};
    const auto end = now + 9s;
    bool healthy = true;
    const auto age = [&](const DepartureOrder::Entry& peer) -> std::optional<Time> {
        if (saved.on_bypass(peer) && !healthy) return {};
        return 50;
    };
    SECTION("The original deadline is binding") {
        const auto hold = saved.resume(request,owner,f.motion,now,end,age);
        REQUIRE(hold);
        CHECK(hold->until == end);
        CHECK(hold->reason == QueueWait::Reason::Forecast);
        CHECK_FALSE(saved.resume(request,owner,f.motion,end,end,age));
        return;
    }
    SECTION("Different position") { member(f.fleet,entry).pose->x += 2; }
    SECTION("Different dimensions") { member(f.fleet,entry).radius = 3.; }
    SECTION("Another reservation") { member(f.held,entry).edges.pop_back(); }
    SECTION("Missing State") { healthy = false; }
    CHECK_FALSE(saved.resume(request,owner,f.motion,now,end,age));
}

TEST_CASE("A released detour needs a valid and independent reservation", "[queue-departure][queue-route]") {
    Frame f(3,b33());
    const auto& e = f.order.sequence.back();
    auto& issued = member(f.held,e);
    auto& robot = member(f.fleet,e);
    SECTION("Only the horizon changed") {
        issued.edges.resize(e.anchor);
        issued.nodes.resize(e.anchor + 1);
    }
    SECTION("The original direction is still reserved") {
        issued.edges.resize(e.anchor + 1);
        issued.edges.back() = e.edges.front();
        issued.nodes.resize(e.anchor + 2);
        issued.nodes.back() = f.graph.edges[e.edges.front()].to;
    }
    SECTION("An unrelated order") { issued.key += "-other"; }
    SECTION("Duplicated bypass") { f.order.sequence.push_back(e); }
    SECTION("A new map") { ++issued.version; }
    SECTION("The old anchor no longer matches") { issued.nodes[e.anchor] = issued.nodes.front(); }
    SECTION("Reversed second edge") { issued.edges.back() = 28; }
    SECTION("The robot has not reached the boundary") { --issued.reached; }
    SECTION("Missing footprint") { robot.radius.reset(); }
    SECTION("Stale location") { robot.node = "n009"; }
    SECTION("Different State order") { robot.pose->order += "-other"; }
    SECTION("Conflicting State and reservation index") { robot.pose->sequence += 2; }
    SECTION("The real body lies on another exit") {
        const auto& stop = f.graph.nodes.at(f.graph.node_index.at("n040"));
        robot.pose->x = stop.x;
        robot.pose->y = stop.y;
    }
    SECTION("A later edge blocks the exit for another member") {
        const auto target = f.graph.node_index.at("n040");
        issued.edges.push_back(f.graph.edges.size());
        f.graph.edges.push_back({"new",issued.nodes.back(),target,4});
        issued.nodes.push_back(target);
    }
    SECTION("Crossing inside an edge without a shared node") {
        const auto end = issued.nodes.back();
        const auto& crossing = f.graph.nodes.at(f.graph.node_index.at("n040"));
        f.graph.nodes[end].x = crossing.x - 16;
        f.graph.nodes[end].y = crossing.y + 3;
    }
    SECTION("The detour of the remaining robot is blocked") {
        const auto target = f.via.nodes.at(1);
        issued.edges.push_back(f.graph.edges.size());
        f.graph.edges.push_back({"new",issued.nodes.back(),target,4});
        issued.nodes.push_back(target);
    }
    SECTION("Missing stopped member") {
        std::erase_if(f.waiting,[&](const auto& p) { return p.key == f.order.sequence[1].key; });
    }
    SECTION("The departure is also reported as a stopped member") { f.waiting.push_back(issued); }
    CHECK_FALSE(f.compare());
}

TEST_CASE("An independent member can leave from any position after the leader", "[queue-departure]") {
    Frame f(3,b33());
    const auto e = f.order.sequence.back();
    auto& issued = member(f.held,e);
    auto& robot = member(f.fleet,e);
    SECTION("Before the remaining robot") {
        std::swap(f.order.sequence[1],f.order.sequence.back());
    }
    SECTION("The first edge was confirmed") {
        ++issued.reached;
        robot.node = "n009";
        robot.pose.reset();
    }
    SECTION("Only the leader and the waiting robot remain") {
        f.order.sequence.erase(f.order.sequence.begin()+1);
    }
    const auto result = f.compare();
    REQUIRE(result);
    REQUIRE(result->wait);
    REQUIRE(result->bypasses.size() == 1);
    CHECK(result->bypasses.front() == e.key);
}
