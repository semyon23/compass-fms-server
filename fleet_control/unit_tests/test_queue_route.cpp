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

struct Frame {
    Graph graph = replay::read_map(json::parse(std::ifstream(
        fixtures / archive().at("mapFile").get<std::string>())).at("map"));
    DepartureOrder order{.map=graph.map_id, .version=graph.version, .checked_exits=true};
    std::vector<ProtectedRoute> held, paths, waiting;
    std::vector<TrafficOccupant> fleet;
    ProtectedRoute wanted;
    routing::Route via;
    DetourObservation motion;
    TrafficPassages claims;
    std::size_t free{};

    explicit Frame(std::size_t index) {
        const auto& row = archive().at("samples").at(index);
        for (const auto& member : archive().at("sequence"))
            order.sequence.push_back({member.at("robot"),member.at("key"),member.at("anchor"),member.at("edges")});
        order.revision = archive().at("revision");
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

TEST_CASE("B32 evaluates the detour produced by the live gate with the opposing request still present",
          "[queue-route][decision-replay]") {
    for (auto index : {0u, 1u}) {
        Frame f(index);
        const auto& row = archive().at("samples").at(index);
        const TimedDetourPlanner planner{f.graph,1.};
        routing::Router router(f.graph,1.);
        const auto observations = [&](const ProtectedRoute& held) { return replay::read_motion(row, held); };
        const auto waiting = [&](std::uint32_t node) { return row.at("can_wait").at(std::to_string(node)).get<bool>(); };
        const auto opposing = [&](std::span<const std::uint32_t> path) {
            for (const auto& peer : row.at("ready_opposing"))
                if (std::ranges::equal(path, peer.at("path").get<std::vector<std::uint32_t>>()))
                    return peer.at("queued").get<bool>();
            throw std::logic_error("B32 has no such path");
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
        CHECK(result->action == (index ? QueueRoute::Action::Detour : QueueRoute::Action::Wait));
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
