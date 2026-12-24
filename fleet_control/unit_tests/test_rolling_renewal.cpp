#include "traffic/RollingRenewal.hpp"
#include "traffic/BaseBoundary.hpp"
#include "missions/PassTrace.hpp"
#include "traffic/GrantQueue.hpp"
#include "unit_tests/ReplayScene.hpp"
#include <cstdlib>
#include <fstream>

namespace {
using namespace traffic;
using Action = RenewalCheck::Action;
using Part = TrafficPassages::Part;
using Json = nlohmann::json;

struct Road {
    Graph graph;
    TrafficPassages claims;
    const std::array<std::uint32_t, 2> issued{0, 1};
    const std::array<std::uint32_t, 3> path{1, 2, 3};
    RollingRenewal request{issued, path, 1, 2, true};
    bool safe = true;
    Road() {
        graph.map_id = "road";
        for (const auto* id : {"A","P","X","Z","S"}) graph.nodes.push_back({id});
        for (unsigned i = 0; i < 3; ++i) graph.edges.push_back({std::to_string(i), i, i+1, 3.});
        claims.add("road", "P", "L", Part::Retained);
        claims.add("road", "X", "L", Part::UnreleasedTail, {"P","Z"});
    }
    void follow(std::string_view robot) {
        claims.add("road", "P", robot, Part::UnreleasedTail, {"A","X"});
        claims.add("road", "X", robot, Part::UnreleasedTail, {"P","Z"});
    }
    RenewalCheck check() const {
        return request.check(graph, GrantWindow(graph, 1.), claims, "L", [&]{ return safe; });
    }
};

TEST_CASE("A moving leader keeps its issued edge and adds only the proposed edge", "[rolling-renewal]") {
    Road r;
    SECTION("The uncontested path keeps the ordinary multi-edge rule") {
        r.request.proposed = 2;
        r.request.independent = false;
        r.claims.add("elsewhere", "P", "B", Part::Retained);
        CHECK(r.check().action == Action::Clear);
        r.claims.add("road", "Z", "C", Part::Retained);
        CHECK(r.check().action == Action::Hold);
        CHECK(r.check().resource == "Z");
        return;
    }
    r.follow("B");
    SECTION("Same entrance and exit on both nodes") {
        CHECK(r.check().action == Action::Forward);
        CHECK(r.check().owner == "B");
        CHECK(r.check().resource == "P");
        return;
    }
    SECTION("All followers must agree even beyond the owner list") {
        r.follow("C");
        r.follow("D");
        CHECK(r.check().action == Action::Forward);
        r.claims.add("road", "X", "E", Part::UnreleasedTail, {"P","S"});
    }
    SECTION("A new departure from the anchor invalidates a long queue") {
        r.follow("C");
        r.claims.add("road", "P", "D", Part::UnreleasedTail, {"A","S"});
    }
    SECTION("A foreign reservation at the anchor blocks") { r.claims.add("road","P","C",Part::Retained); }
    SECTION("A foreign reservation at the stop blocks") { r.claims.add("road","X","C",Part::Retained); }
    SECTION("An unknown direction during confirmation blocks") { r.claims.add("road","X","D",Part::UnreleasedTail); }
    SECTION("A turn back blocks") { r.claims.add("road","X","D",Part::UnreleasedTail,{"P","P"}); }
    SECTION("An oncoming robot blocks") { r.claims.add("road","P","C",Part::UnreleasedTail,{"X","A"}); }
    SECTION("A junction at the anchor blocks") { r.graph.edges.push_back({"side",4,1,1.}); }
    SECTION("A junction at the stop blocks") { r.graph.edges.push_back({"side",2,4,1.}); }
    SECTION("Do not blame the following robot when the exit is occupied") {
        r.request.clear = 1;
        r.request.exit_blocker = "parked";
        CHECK(r.check().resource == "Z");
        CHECK(r.check().owner == "parked");
    }
    SECTION("No stop or opposing lane") { r.safe = false; }
    SECTION("Do not change a group decision") { r.request.independent = false; }
    SECTION("No long grant") { r.request.proposed = 2; }
    SECTION("No automatic extension through a terminal") { r.request.path = r.request.path.first(2); }
    SECTION("No extension from an idle or stopped robot") { r.request.issued = r.request.issued.last(1); }
    SECTION("No mismatched anchor") { r.request.path = r.request.path.last(2); }
    CHECK(r.check().action == Action::Hold);
}

TEST_CASE("An unconfirmed direction never makes a free or reserved claim a follower", "[rolling-renewal]") {
    Road road;
    const std::vector<std::vector<std::string>> route{{"A","P","X","Z"}};
    SECTION("Direction is unknown after a stream change") {
        road.claims.add_active_step("road","B",route,{0,0,1,false});
    }
    SECTION("Only the anchor is shared") {
        road.claims.add("road","P","B",Part::UnreleasedTail,{"A","X"});
    }
    SECTION("Only the proposed stop is shared") {
        road.claims.add("road","X","B",Part::UnreleasedTail,{"P","Z"});
    }
    SECTION("An update already holds the following edge") {
        road.claims.add_active_step("road","B",route,{0,0,3,true});
    }
    CHECK(road.check().action == Action::Hold);
}

TEST_CASE("A new reservation can close the exit after renewal planning", "[rolling-renewal]") {
    Road road;
    road.follow("B");
    REQUIRE(road.check().action == Action::Forward);
    ProtectedRoute next{"L","job/0/s0","road",0,{0,1,2},{0,1},0};
    const auto before = next;
    const grant_queue::Review review{};
    REQUIRE(review.select(true, {}, {}, next) == grant_queue::Check::Route);
    bool occupied = false;
    const auto clear = [&](const auto& test){
        CHECK(test.nodes.back() == 3);
        return !occupied;
    };
    const auto stop = [](auto after){ return after == 3; };
    CHECK(grant_queue::exit_clear(road.graph, next, 2, clear, stop));
    occupied = true;
    CHECK_FALSE(grant_queue::exit_clear(road.graph, next, 2, clear, stop));
    CHECK(next == before);
}

TEST_CASE("Renewal diagnostics distinguish a check from an actual reservation", "[rolling-renewal][traffic-pass]") {
    replay::PassTrace trace;
    std::vector<Json> log;
    trace.configure("job", [&](const auto& row){ log.push_back(Json::parse(row)); });
    ProtectedRoute held{"L","job/0/s0","road",1,{0,1},{0},0};
    Road road;
    road.follow("B");
    const auto record = [&](int revision) {
        trace.begin();
        trace.renewal("job", held, revision, "P", "X", road.check());
    };
    road.safe = false;
    record(1);
    record(1);
    REQUIRE(log.size() == 1);
    CHECK(log.front().at("type") == "renewal");
    CHECK(log.front().at("advance") == false);
    CHECK(log.front().at("resource") == "X");
    CHECK(log.front().at("owner") == "");
    road.safe = true;
    record(1);
    record(2);
    REQUIRE(log.size() == 3);
    CHECK(log[1].at("pass") == 3);
    CHECK(log[1].at("reason") == "following_horizon");
    CHECK(log[1].at("owner") == "B");
    CHECK(log[1].at("advance") == true);
    CHECK(log[1].at("held_end") == "P");
    CHECK(log[1].at("proposed") == "X");
    CHECK(log[2].at("revision") == 2);
    trace.renewal("job", held, 2, "P", "X", {Action::Hold,"recheck_route",{},"D","node Z is reserved"});
    REQUIRE(log.size() == 4);
    CHECK(log.back().at("detail") == "node Z is reserved");
    CHECK(log.back().at("owner") == "D");
    CHECK(log.back().at("advance") == false);
    trace.configure("job", [](const auto&){ throw std::runtime_error("offline"); });
    CHECK_NOTHROW(record(2));
    CHECK_FALSE(trace.selected("job"));
    CHECK(road.check().action == Action::Forward);
}

TEST_CASE("B23 and B24 distinguish a future following claim from a physical reservation",
          "[.][rolling-renewal-log]") {
    const auto* file = std::getenv("FMS_TRAFFIC_REPLAY_LOG");
    if (!file) SKIP("provide B23 or B24");
    std::ifstream input(file);
    REQUIRE(input.is_open());
    constexpr std::string_view header = "[traffic-replay-map] ", entry = "[traffic-replay] ";
    Graph graph;
    std::optional<GrantWindow> window;
    ProtectedRoute follower;
    std::size_t accepted = 0, blocked = 0, released = 0;
    for (std::string line; std::getline(input, line);) {
        if (auto pos = line.find(header); pos != line.npos) {
            const auto map = Json::parse(line.substr(pos + header.size()));
            graph = replay::read_map(map);
            window.emplace(graph, map.at("speed").get<double>());
            continue;
        }
        auto pos = line.find(entry);
        if (pos == line.npos) continue;
        const auto f = Json::parse(line.substr(pos + entry.size()));
        const auto pass = f.at("pass").get<int>();
        const auto id = f.at("mission").get<std::string>();
        const bool b24 = id.contains("-B24-");
        if (b24 && id.ends_with("-12") && pass <= 975)
            follower = f.at("wanted").get<ProtectedRoute>();
        const bool leader = b24 && id.ends_with("-10") && pass >= 959 && pass <= 975;
        const bool behind = b24 && id.ends_with("-12") && (pass == 1016 || pass == 1020);
        const bool previous = !b24 && pass == 707 && id.ends_with("-10");
        if (!leader && !behind && !previous) continue;
        CAPTURE(pass, id);
        REQUIRE(window);
        const auto path = f.at("wanted").get<ProtectedRoute>();
        const auto held = f.at("held").get<std::vector<ProtectedRoute>>();
        const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto base = std::ranges::find(held, path.robot, &ProtectedRoute::robot);
        REQUIRE(base != held.end());
        const auto gate = FixedRouteGate{}.plan_extension(graph, fleet, held, path, [](auto){ return true; });
        if (!leader) {
            const bool passed = pass == 1020;
            CHECK(gate.blocking_robot == (previous ? "amr-03" : "amr-02"));
            const auto open = base->nodes.size() + (passed ? 2 : 1);
            REQUIRE(gate.free_nodes == open);
            auto probe = path;
            probe.nodes.resize(open);
            probe.edges.resize(open - 1);
            CHECK(FixedRouteGate{}.check(graph, fleet, held, probe).granted);
            CHECK_FALSE(grant_queue::exit_clear(graph, probe, path.edges.at(open-1),
                [&](const auto& test){ return FixedRouteGate{}.check(graph, fleet, held, test).granted; },
                [](auto){ return true; }));
            CHECK(f.at("window_edges") == (passed ? 2 : 0));
            if (passed) ++released; else ++blocked;
            continue;
        }
        REQUIRE(gate.granted);
        REQUIRE_FALSE(f.at("base_request").get<bool>());
        REQUIRE(f.at("window_edges") == 1);
        REQUIRE(f.at("remaining") == 3821);
        REQUIRE(f.at("opposing").empty());
        REQUIRE(f.at("parking").at("1") == true);
        REQUIRE(f.at("following_stops").at("26/61/27") == true);
        // Снимок хранит string_view. Обе последовательности живут до конца проверки.
        std::vector<std::vector<std::string>> names;
        names.reserve(2);
        TrafficPassages claims;
        // Сопоставляем обе заявки с фактическим резервом на этом проходе.
        for (const auto* route : std::array<const ProtectedRoute*,2>{&path, &follower}) {
            const auto current = std::ranges::find(held, route->key, &ProtectedRoute::key);
            REQUIRE(current != held.end());
            REQUIRE(route->nodes.size() >= current->nodes.size());
            REQUIRE(std::ranges::equal(std::span(route->nodes).first(current->nodes.size()), current->nodes));
            auto& nodes = names.emplace_back();
            for (auto i : route->nodes) nodes.push_back(graph.nodes.at(i).id);
            claims.add_active_step(graph.map_id, route->robot, names,
                {names.size()-1, current->reached, current->nodes.size(), true});
        }
        const auto tail = std::span(path.nodes).subspan(base->nodes.size()-1);
        const auto issued = std::span(base->nodes).subspan(base->reached);
        const auto can_wait = [&](auto i){ return claims.can_wait(graph.map_id, graph.nodes.at(i).id, path.robot); };
        CHECK_FALSE(can_wait(tail[0]));
        CHECK_FALSE(can_wait(tail[1]));
        const auto stop = [&] {
            return claims.can_wait_following(graph.map_id, graph.nodes[tail[1]].id, path.robot,
                {graph.nodes[tail[0]].id, graph.nodes[tail[2]].id});
        };
        const auto edges = std::span(path.edges).subspan(base->edges.size());
        const auto clear = gate.released_nodes - base->nodes.size();
        const BoundaryRequest review{issued,{tail, edges, f.at("remaining").get<Time>()},clear,{}};
        const auto choice = choose_boundary(*window, review, {
            .can_wait = can_wait, .parking = [&](std::size_t i){ return f.at("parking").at(std::to_string(i)).get<bool>(); },
            .opposing = [](auto){ return false; }, .following = [&](auto i){ return i == 1 && stop(); }});
        REQUIRE(choice.edges == 1);
        const RollingRenewal request{issued,tail,choice.edges,clear,true};
        const auto result = request.check(graph, *window, claims, path.robot, stop);
        CAPTURE(result.reason, result.owner, result.resource, clear, issued.size());
        REQUIRE(result.action == Action::Forward);
        CHECK(result.resource == "n048");
        CHECK(result.owner == "amr-05");
        ++accepted;
    }
    REQUIRE((accepted == 17 || accepted == 0));
    CHECK(blocked == 1);
    CHECK(released == (accepted ? 1 : 0));
}
} // namespace
