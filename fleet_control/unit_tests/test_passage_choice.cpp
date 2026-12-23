#include "LinkedFrame.hpp"
#include "traffic/PassageChoice.hpp"
#include "traffic/RouteReview.hpp"
#include "traffic/TrafficPassages.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using Result = PassageOption::Result;
using Tail = ContinuationRequest::Tail;
using replay::json;
using replay::LinkedFrame;

TrafficPassages passages(const Graph& graph, const LinkedFrame& f) {
    TrafficPassages p;
    for (const auto& route : f.plans) {
        const auto& base = *std::ranges::find(f.bases, route.robot, &ProtectedRoute::robot);
        for (auto k = base.reached; k < route.nodes.size(); ++k)
            p.add(graph.map_id, graph.nodes.at(route.nodes[k]).id, route.robot,
                  k < base.nodes.size() ? TrafficPassages::Part::Retained :
                                          TrafficPassages::Part::UnreleasedTail);
    }
    return p;
}

routing::Route from_log(const Graph& g, const json& nodes) {
    routing::Route route;
    for (const auto& node : nodes) {
        auto id = g.node_index.at(node.get<std::string>());
        if (!route.nodes.empty()) {
            auto found = std::ranges::find_if(g.edges, [&](const GraphEdge& e) {
                return e.from == route.nodes.back() && e.to == id;
            });
            REQUIRE(found != g.edges.end());
            route.edges.push_back(found - g.edges.begin());
        }
        route.nodes.push_back(id);
    }
    return route;
}

// Разрешение с предыдущей строки не переносим в новый кадр.
// RouteReview хранит только поиск и первоначальный срок.
void check_live_frame(RouteReview& review, const RouteScene& scene, ContinuationRequest q,
                      std::span<const PassageRoute> routes, const json& frame, std::string_view line) {
    const auto& row = frame.at("before_passage");
    const auto& base = scene.held.at(q.plan.robot);
    GateResult gate{row.at("granted").get<bool>(), row.at("reason").get<std::string>(),
                    row.at("nodes").get<std::size_t>()};
    gate.blocking_robot = row.at("blocker").get<std::string>();
    if (!row.at("detour").is_null()) {
        gate.detour = from_log(scene.graph, frame.at("detour"));
        gate.detour->seconds = row.at("detour").at("seconds").get<double>();
        q.detour = &*gate.detour;
    }
    q.routes = routes;
    auto before = gate;
    REQUIRE(can_review_passage(gate, base.nodes.size(), true));
    const auto result = review.evaluate(scene, q, {});
    REQUIRE(result.passage);
    const auto& decision = *result.passage;
    const auto applied = apply_continuation(result, base, q.plan, gate);
    const auto record = replay::continuation_record(result, before, applied, {});
    if (line == "1929") {
        CHECK_FALSE(applied);
        CHECK_FALSE(gate.granted);
        CHECK_FALSE(decision.selected);
        CHECK(record.at("passage").at("options").at(1).at("result") == "deadline");
        return;
    }
    REQUIRE(applied);
    REQUIRE(gate.detour);
    if (line == "1952") {
        // Маршруты нашёл рабочий код, включая путь через вторую ветвь.
        REQUIRE(decision.options.size() == 4);
        CHECK(decision.selected == 3);
        CHECK(decision.options[2].clear == 2);
        CHECK(decision.options[2].edges == 0);
        CHECK(decision.options[2].result == Result::NoStop);
        CHECK(record.at("passage").at("options").at(2).at("blocker") == "amr-06");
        REQUIRE(result.edges == 2);
        CHECK(gate.detour->edges == before.detour->edges);
        CHECK(scene.graph.nodes.at(gate.detour->nodes.at(2)).id == "n080");
    } else {
        REQUIRE(line == "2030");
        CHECK(decision.selected == 1);
        REQUIRE(result.edges == 3);
        CHECK(scene.graph.nodes.at(gate.detour->nodes.at(3)).id == "n044");
    }
    CHECK(gate.released_nodes == base.nodes.size() + result.edges);
    std::vector<ProtectedRoute> held;
    for (const auto& r : routes) held.push_back(r.base);
    replay::replay_continuation(scene.graph, scene.fleet, held, base, q.plan, record, {}, before);
    CHECK(replay::gate_record(before,{}) == replay::gate_record(gate,{}));
}

TEST_CASE("B16: evaluate all exits of the same fork before picking a detour",
          "[passage-choice][passage-live][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto data = json::parse(std::ifstream(dir / "v10_passage_groups.json"));
    const auto map = json::parse(std::ifstream(dir / "v10_fork_followers.json")).at("map");
    const auto g = replay::read_map(map);
    routing::Router router(g, map.at("speed").get<double>());
    const GrantWindow window(g, map.at("speed").get<double>());
    const std::string eight = "amr-03", two = "amr-06", four = "amr-01", seven = "amr-02";
    RouteReview review;
    for (const auto& [line, frame] : data.at("frames").items()) {
        CAPTURE(line);
        LinkedFrame saved(g, frame);
        const auto routes = saved.routes();
        const auto& plan = *std::ranges::find(saved.plans, eight, &ProtectedRoute::robot);
        std::map<std::string, ProtectedRoute> held;
        for (const auto& base : saved.bases) held.emplace(base.robot, base);
        const auto original = held;
        const auto p = passages(g, saved);
        const RouteScene scene{g, router, window, saved.fleet, held, {}, [&](const auto& path, auto i, auto skip) {
            const auto v = path.nodes.at(i);
            const auto it = frame.at("approved_stops").find(std::to_string(v));
            if (it != frame.at("approved_stops").end() && !it->template get<bool>()) return false;
            return i == path.edges.size() || p.can_wait(g.map_id, g.nodes.at(v).id, path.robot, skip);
        }};
        const auto left = std::max<Time>(0, DetourTiming::max_exit_wait - frame.at("wait_ms").get<Time>());
        const ContinuationRequest q{plan, Tail::Confirmed, 0, left, [&](const auto& owner) {
            return frame.at("observations").contains(owner.robot) ? replay::read_motion(frame, owner) : DetourObservation{};
        }};
        std::vector<routing::Route> variants;
        if (line == "1929" || line == "1952") {
            const auto from = held.at(eight).nodes.back(), goal = plan.nodes.back();
            auto shortest = router.route(from, std::span(&goal, 1));
            REQUIRE(shortest);
            variants.push_back(*shortest);
            const auto other = router.route(from, std::span(&goal, 1),
                [&](auto, auto to) { return to != shortest->nodes.at(1); });
            REQUIRE(other);
            variants.push_back(*other);
        }
        if (frame.contains("detour")) variants.push_back(from_log(g, frame.at("detour")));
        const auto result = compare_passage_routes(scene, q, routes, variants);
        if (frame.contains("before_passage")) check_live_frame(review, scene, q, routes, frame, line);
        REQUIRE(result.options.size() == variants.size() + 1);
        CHECK(held == original);
        const auto& first = result.options[0];
        if (line == "1565") {
            CHECK(first.blocker == two);
            CHECK_FALSE(result.selected);
        } else if (line == "1737") {
            CHECK(first.blocker == two);
            CHECK(first.neighbors.at(four) == PassageClaim::Base);
            CHECK(result.options[1].neighbors.at(four) == PassageClaim::Horizon);
            CHECK(result.selected == 1);
        } else if (line == "1929") {
            // До появления №7 ждать здесь можно. Срок для №4 всё равно слишком велик.
            const auto& wait = result.options[1];
            CHECK(wait.at_stop.empty());
            CHECK(wait.blocker == four);
            CHECK(wait.result == Result::Deadline);
            CHECK(wait.release == 27'629);
            CHECK_FALSE(result.selected);
        } else if (line == "1952") {
            const auto& wait = result.options[1];
            const auto& approach = result.options[2];
            const auto& via = result.options[3];
            REQUIRE(wait.score);
            CHECK(wait.score->drive == frame.at("recorded").at(1).at("drive_ms").get<Time>());
            CHECK(wait.release == frame.at("recorded").at(1).at("wait_ms").get<Time>());
            CHECK(wait.blocker == four);
            CHECK(wait.at_stop.contains(seven));
            CHECK(wait.result == Result::NoStop);
            CHECK(wait.release > left);
            CHECK_FALSE(wait.score->usable);
            CHECK(approach.blocker == two);
            CHECK(approach.clear == 2);
            CHECK(g.nodes.at(variants[1].nodes.at(3)).id == "n044");
            CHECK(window.is_junction(variants[1].nodes.at(1)));
            CHECK(window.is_junction(variants[1].nodes.at(2)));
            CHECK_FALSE(approach.release);
            CHECK(approach.edges == 0);
            CHECK(approach.result == Result::NoStop);
            CHECK(via.group.members.contains(four));
            CHECK_FALSE(via.neighbors.contains(four));
            CHECK(via.neighbors.at(seven) == PassageClaim::Horizon);
            CHECK(via.result == Result::Drive);
            REQUIRE(via.edges == 2);
            CHECK(g.nodes.at(variants[2].nodes[via.edges]).id == "n080");
            CHECK(result.selected == 3);
        } else {
            REQUIRE(line == "2030");
            REQUIRE(result.selected == 1);
            const auto& returned = result.options[1];
            CHECK(returned.result == Result::Drive);
            REQUIRE(returned.edges == 3);
            CHECK(g.nodes.at(variants[0].nodes[returned.edges]).id == "n044");
        }
    }
}

// S — место ожидания до X. Лидер освобождает X по ребру XE.
// Путь через D свободен, пока очередь не выбрала Y → D → Z.
struct Fork {
    Graph graph{.map_id="factory", .version=1};
    std::map<std::string, ProtectedRoute> held;
    std::vector<TrafficOccupant> fleet;
    std::vector<RequiredDeparture> exits;
    bool stop_at_s = true;
    bool ready_peer = false;
    Time left = DetourTiming::max_exit_wait;
    DetourObservation state{.fresh=true, .moving_order=DetourOrder{1, 3}, .confirmed_exit_edges=1};

    Fork() {
        for (const char ch : std::string_view{"ASXGEDYZ"}) {
            auto id = std::string(1, ch);
            graph.node_index[id] = graph.nodes.size();
            graph.nodes.push_back({id, 3. * graph.nodes.size(), 0.});
        }
        const auto link = [&](std::string id, double length) {
            graph.edge_index[id] = graph.edges.size();
            graph.edges.push_back({id, node(id[0]), node(id[1]), length});
        };
        link("AS",1); link("SX",1); link("XG",1); link("XE",2);
        link("AD",6); link("DG",5); link("YD",2); link("DZ",2);
        for (const auto& b : {path("R","A"), path("L","XE"), path("P","Y")}) {
            held.emplace(b.robot, b);
            fleet.push_back({b.robot, graph.map_id, graph.nodes[b.nodes[0]].id, true, true});
        }
    }

    std::uint32_t node(char c) const { return graph.node_index.at(std::string(1,c)); }

    ProtectedRoute path(std::string id, std::string_view nodes) const {
        ProtectedRoute r{id, id + "/step", graph.map_id, 1};
        for (std::size_t k = 0; k < nodes.size(); ++k) {
            r.nodes.push_back(node(nodes[k]));
            if (k) r.edges.push_back(graph.edge_index.at(std::string(nodes.substr(k-1,2))));
        }
        return r;
    }

    PassageChoice compare(Tail tail = Tail::Confirmed, bool earlier = false) const {
        routing::Router router(graph, 1.);
        const GrantWindow window(graph, 1.);
        const auto plan = path("R","ASXG"), peer = path("P","YDZ");
        const auto& leader = held.at("L");
        const std::array routes{PassageRoute{held.at("R"), plan}, PassageRoute{leader, leader},
                                PassageRoute{held.at("P"), peer}};
        const auto via = path("R","ADG");
        const std::array variants{routing::Route{via.nodes, via.edges, 0.}};
        const RouteScene scene{graph, router, window, fleet, held, exits, [&](const auto& r, auto i, auto) {
            return stop_at_s || r.nodes[i] != node('S');
        }};
        const ContinuationRequest request{plan, tail, 0, left, [&](const auto& b) {
            if (b.robot == "P" && ready_peer) return DetourObservation{.boundary_state_ms=123};
            return state;
        }};
        return compare_passage_routes(scene, request, routes, variants, std::span(&peer, earlier ? 1 : 0));
    }

    GateResult offer() const {
        const auto via = path("R","ADG");
        return {true, "free detour", 3, routing::Route{via.nodes,via.edges,11.}};
    }

    RouteContinuation live(RouteReview& review, GateResult& gate, Time elapsed = 0,
                           bool earlier = false, bool missing = false, std::string_view route = "ASXG") const {
        routing::Router router(graph, 1.);
        const GrantWindow window(graph, 1.);
        const auto plan = path("R", route), peer = path("P","YDZ");
        const auto& leader = held.at("L");
        const std::array routes{PassageRoute{held.at("R"), plan}, PassageRoute{leader, leader},
                                PassageRoute{held.at("P"), peer}};
        const RouteScene scene{graph, router, window, fleet, held, exits, [&](const auto& r, auto i, auto) {
            return stop_at_s || r.nodes[i] != node('S');
        }};
        const ContinuationRequest request{plan, Tail::Confirmed, 0, left,
            [&](const auto& base) { return base.robot == "L" ? state : DetourObservation{}; }, {},
            std::span(routes).first(missing ? 2 : 3), std::span(&peer, earlier ? 1 : 0),
            gate.detour ? &*gate.detour : nullptr};
        return review.evaluate(scene, request, RouteReview::Clock::time_point{} + std::chrono::milliseconds(elapsed));
    }
};

TEST_CASE("Passage review preserves a reserved approach and a pending wait", "[passage-live]") {
    const Fork f;
    auto gate = f.offer();
    REQUIRE(can_review_passage(gate, 1, false));
    SECTION("Only part of the detour was released") { --gate.released_nodes; }
    SECTION("A new path was already approved") { gate.shorter_tail = true; }
    SECTION("The first junction sets the limit") { gate.first_approach = true; }
    SECTION("Approach the fork before turning") { gate.review_at_fork = true; }
    SECTION("The traffic gate is already waiting") { gate.wait.emplace(); }
    SECTION("No change to the original path") {
        gate = {true,"",4};
        CHECK(can_review_passage(gate, 1, true));
        CHECK_FALSE(can_review_passage(gate, 1, false));
        return;
    }
    CHECK_FALSE(can_review_passage(gate, 1, true));
    CHECK_FALSE(can_review_passage(gate, 1, false));
}

TEST_CASE("A gate detour competes with a confirmed approach or a short wait", "[passage-live]") {
    using Action = RouteContinuation::Action;
    Fork f;
    RouteReview review;
    const auto plan = f.path("R","ASXG");
    const auto& base = f.held.at("R");
    auto gate = f.offer();
    const auto saved = f.held;
    SECTION("Advance only to the stop before X") {
        auto result = f.live(review, gate);
        REQUIRE(result.action == Action::Approach);
        REQUIRE(apply_continuation(result, base, plan, gate));
        CHECK_FALSE(gate.detour);
        CHECK(gate.released_nodes == 2);
        CHECK(result.waiting_for == "L");
    }
    SECTION("A new State from L is sufficient, R has not moved") {
        // Лидер физически занимает S. После выезда L разрешение на остановку
        // в S остаётся тем же. Изменяем только State и прогресс его резерва.
        f.held.at("L") = f.path("L","SXE");
        f.fleet.at(1).node = "S";
        f.state.confirmed_exit_edges = 2;
        const auto before = f.held;
        const auto hold = f.live(review, gate);
        REQUIRE(hold.action == Action::WaitForExit);
        REQUIRE(apply_continuation(hold, base, plan, gate));
        CHECK_FALSE(gate.granted);
        CHECK(gate.blocking_robot == "L");
        const auto limit = review.deadline();
        gate = f.offer();
        CHECK(f.live(review, gate, 200).action == Action::WaitForExit);
        CHECK(review.deadline() == limit);
        CHECK(f.held == before);
        f.held.at("L").reached = 2;
        f.fleet.at(1).node = "E";
        f.state = {};
        gate = {true,"",4};
        const auto next = f.live(review, gate, 400);
        REQUIRE(next.action == Action::Continue);
        REQUIRE(next.passage);
        CHECK(next.passage->selected == 0);
        CHECK(next.passage->options.front().clear == 3);
        CHECK(f.held.at("R") == saved.at("R"));
        return;
    }
    SECTION("Turning onto a short branch does not release the occupied crossing") {
        gate = {true, "", 3};
        const auto original = f.path("R","ADG");
        const auto result = f.live(review, gate, 0, false, false, "ADG");
        REQUIRE(result.action == Action::TurnToStop);
        REQUIRE(result.waiting_for == "L");
        REQUIRE(apply_continuation(result, base, original, gate));
        REQUIRE(gate.detour);
        CHECK(gate.detour->nodes.at(1) == f.node('S'));
        CHECK(gate.detour->nodes.back() == f.node('G'));
        CHECK(gate.released_nodes == 2);
        CHECK(review.deadline().has_value());
    }
    SECTION("The original deadline still applies after another State") {
        f.stop_at_s = false;
        f.left = 3000;
        REQUIRE(f.live(review, gate).action == Action::WaitForExit);
        const auto until = review.deadline();
        CHECK(f.live(review, gate, 500).action == Action::WaitForExit);
        const auto skip = f.live(review, gate, 501);
        REQUIRE(skip.action == Action::ReplaceTail);
        CHECK(review.deadline() == until);
        REQUIRE(apply_continuation(skip, base, plan, gate));
        CHECK(gate.detour->nodes.at(1) == f.node('D'));
    }
    SECTION("The proposal changed before application") {
        auto choice = f.live(review, gate);
        ++gate.detour->edges.front();
        CHECK_FALSE(apply_continuation(choice, base, plan, gate));
    }
    SECTION("Incomplete map snapshot") {
        CHECK(f.live(review, gate, 0, false, true).action == Action::Recheck);
    }
    SECTION("Stale movement does not override an earlier exit") {
        f.state.fresh = false;
        const auto result = f.live(review, gate, 0, true);
        REQUIRE(result.passage);
        CHECK(result.action == Action::Recheck);
        CHECK_FALSE(result.passage->selected);
        CHECK(result.passage->options.back().result == Result::PriorGrant);
    }
    CHECK(f.held == saved);
}

TEST_CASE("A safe approach overlaps motion but does not extend the exit deadline", "[passage-choice]") {
    Fork f;
    const auto original = f.held;
    f.left = 2'000 + DetourTiming::limits.release_margin;
    const auto approach = f.compare();
    REQUIRE(approach.selected == 0);
    const auto& first = approach.options.front();
    REQUIRE(first.result == Result::Approach);
    CHECK(first.edges == 1);
    REQUIRE(first.score);
    CHECK(first.score->wait == f.left - 1'000);
    CHECK(first.score->finish == 3'000 + first.score->wait);
    CHECK(approach.options[1].result == Result::NoGain);
    CHECK(first.blocker == "L");

    f.stop_at_s = false;
    const auto wait = f.compare();
    REQUIRE(wait.selected == 0);
    CHECK(wait.options[0].result == Result::Wait);
    CHECK(wait.options[0].edges == 0);
    REQUIRE(wait.options[0].score);
    CHECK(wait.options[0].score->wait == f.left);

    f.stop_at_s = true;
    --f.left;
    const auto late = f.compare();
    REQUIRE(late.selected == 1);
    CHECK(late.options[0].result == Result::Deadline);
    CHECK(late.options[1].result == Result::Drive);
    CHECK(f.held == original);
}

TEST_CASE("A plan alone cannot reserve D but an accepted exit must be preserved", "[passage-choice]") {
    Fork f;
    f.state.fresh = false;
    const auto open = f.compare();
    REQUIRE(open.selected == 1);
    CHECK(open.options[0].result == Result::UnknownExit);
    CHECK_FALSE(open.options[0].release);
    CHECK(open.options[1].neighbors.at("P") == PassageClaim::Horizon);
    const auto protected_exit = f.compare(Tail::Confirmed, true);
    CHECK_FALSE(protected_exit.selected);
    REQUIRE(protected_exit.options.size() == 2);
    CHECK(protected_exit.options[1].result == Result::PriorGrant);
}

TEST_CASE("No permission follows from a stale or incompatible snapshot", "[passage-choice]") {
    Fork f;
    CHECK_FALSE(f.compare(Tail::Review).selected);
    CHECK_FALSE(f.compare(Tail::Locked).selected);
    f.state.moving_order.reset();
    const auto paused = f.compare();
    REQUIRE(paused.options.size() == 2);
    CHECK_FALSE(paused.options[0].release);
    f.state.moving_order = DetourOrder{2, 3};
    CHECK(f.compare().selected == 1);
    f.held.at("R").key = "old";
    CHECK(f.compare().options.empty());
}

TEST_CASE("A faster turn must not remove a ready neighbor's exit", "[passage-choice]") {
    Fork f;
    f.graph.edges[f.graph.edge_index.at("AD")].length = 1;
    f.graph.edges[f.graph.edge_index.at("DG")].length = 1;
    // Пока P только планирует ехать через D, разрешено сравнить оба пути.
    CHECK(f.compare().selected == 1);
    f.ready_peer = true;
    const auto decision = f.compare();
    REQUIRE(decision.selected == 0);
    CHECK(decision.options[0].delayed.empty());
    CHECK(decision.options[1].delayed == std::set<std::string>{"P"});
    CHECK(decision.options[1].result == Result::LostExit);
}
} // namespace
