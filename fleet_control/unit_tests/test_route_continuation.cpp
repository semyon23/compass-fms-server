#include "ReplayScene.hpp"
#include "traffic/RouteReview.hpp"
#include "traffic/TrafficDecision.hpp"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <map>
#include <string_view>

namespace {
using namespace traffic;
using Tail = ContinuationRequest::Tail;
using Action = RouteContinuation::Action;

struct Road {
    Graph g{.map_id="road", .version=1};
    std::map<std::string, ProtectedRoute> held;
    std::vector<TrafficOccupant> fleet;
    std::vector<RequiredDeparture> exits;
    std::map<std::string, DetourObservation> observations;
    std::string no_stop;
    bool follow = false;
    explicit Road(bool crossing_at_b = true) {
        for (const char name : std::string_view{"UPKXDBGEFV"}) {
            const auto index = g.nodes.size();
            g.node_index.emplace(std::string(1,name), index);
            g.nodes.push_back({std::string(1,name), double(index * 3), double(index % 3) * 4});
        }
        // P → K → X. Через B короче, через D длиннее. E — выезд из B.
        link("UP", 100); link("PK"); link("KX"); link("XD", 12); link("DG", 3);
        link("XB", 2); link("BG", 2); link("VX");
        if (crossing_at_b) { link("BE", 2); link("FB"); }
    }
    std::uint32_t node(char id) const { return g.node_index.at(std::string(1,id)); }
    void link(std::string id, double length=1) {
        g.edge_index.emplace(id, g.edges.size());
        g.edges.push_back({id,node(id.front()),node(id.back()),length});
    }
    ProtectedRoute path(std::string_view names, std::size_t reached, std::string robot="R") const {
        ProtectedRoute result{robot,robot+"-step",g.map_id,g.version};
        for (std::size_t i=0; i<names.size(); ++i) {
            result.nodes.push_back(node(names[i]));
            if (i) result.edges.push_back(g.edge_index.at(std::string(names.substr(i-1,2))));
        }
        result.reached = reached;
        return result;
    }
    void place(std::string robot, std::string_view nodes, std::size_t reached) {
        held[robot] = path(nodes, reached, robot);
        fleet.push_back({robot,g.map_id,std::string(1,nodes[reached]),false,true});
    }
    void moving(std::string id, std::size_t edges=1) {
        observations[id] = {.fresh=true, .moving_order=DetourOrder{g.version,2}, .confirmed_exit_edges=edges};
    }
    RouteContinuation evaluate(const ProtectedRoute& plan, Tail tail=Tail::Confirmed, Time eta=0,
                               Time left=DetourTiming::max_exit_wait, RouteReview* review=nullptr,
                               RouteReview::Clock::time_point now={}) const {
        routing::Router router(g,1.);
        GrantWindow window(g,1.);
        RouteScene scene{g,router,window,fleet,held,exits,[&](const auto& p, auto at, auto) {
            return no_stop.find(g.nodes[p.nodes[at]].id) == std::string::npos;
        }};
        ContinuationRequest request{plan,tail,eta,left,[&](const auto& r) {
            const auto it=observations.find(r.robot);
            return it==observations.end() ? DetourObservation{} : it->second;
        },[&](const auto&,auto){return follow;}};
        std::vector<PassageRoute> routes;
        for (const auto& [id, base] : held)
            routes.push_back({base, id == plan.robot ? plan : base});
        request.routes = routes;
        return review ? review->evaluate(scene,request,now) : review_continuation(scene,request);
    }
};

TEST_CASE("Review the unissued part during travel, keep the issued turn", "[route-continuation]") {
    Road r;
    r.place("R","UP",0);
    const auto plan = r.path("UPKXDG",0);
    const auto original = r.held;
    auto choice = r.evaluate(plan,Tail::Review,3'000);
    REQUIRE(choice.shortcut);
    CHECK(choice.shortcut->nodes.front() == r.node('P'));
    CHECK(choice.shortcut->nodes.back() == r.node('G'));
    CHECK(choice.action == Action::Approach);
    CHECK(choice.edges == 1); // P → K, до развилки X.
    REQUIRE(choice.scores[0]);
    REQUIRE(choice.scores[1]);
    CHECK(choice.scores[0]->drive == 17'000);
    CHECK(choice.scores[1]->drive == 6'000);
    CHECK(r.held == original);
    CHECK(r.evaluate(plan,Tail::Confirmed).action == Action::Recheck);
    CHECK_FALSE(r.evaluate(plan,Tail::Locked,3'000).shortcut);

    // Право на X → D уже выдано. Старую развилку больше не сравниваем.
    r.held["R"] = r.path("UPKXD",0);
    choice = r.evaluate(plan,Tail::Review,2'000);
    CHECK_FALSE(choice.shortcut);
    REQUIRE(choice.scores[0]);
    CHECK(choice.scores[0]->drive == 3'000);
}

TEST_CASE("A new tail needs confirmation and a useful saving", "[route-continuation]") {
    Road r;
    r.place("R","UPK",2);
    const auto plan = r.path("UPKXDG",2);
    const auto review = r.evaluate(plan,Tail::Review);
    REQUIRE(review.shortcut);
    CHECK(review.action == Action::WaitForBoundary);
    CHECK(review.edges == 0);
    const auto ready = r.evaluate(plan);
    CHECK(ready.action == Action::ReplaceTail);
    REQUIRE(ready.shortcut);
    CHECK(ready.shortcut->nodes == r.path("KXBG",0).nodes);
    CHECK(ready.edges >= 2); // В X останавливаться нельзя.
    r.g.edges[r.g.edge_index.at("XD")].length = 2; // Разница ровно одна секунда.
    CHECK(r.evaluate(plan).action == Action::Continue);
    r.g.edges[r.g.edge_index.at("XD")].length += 0.001;
    CHECK(r.evaluate(plan).action == Action::ReplaceTail);
    r.g.edges[r.g.edge_index.at("BG")].cost = 2;
    CHECK(r.evaluate(plan).action == Action::Continue);
}

TEST_CASE("Only a confirmed exit can justify waiting, without borrowing another deadline",
          "[route-continuation]") {
    Road r;
    r.place("R","UPK",2);
    r.place("L","BE",0);
    r.moving("L");
    const auto plan = r.path("UPKXDG",2);
    const auto saved = r.held;
    const auto pending = r.evaluate(plan);
    REQUIRE(pending.action == Action::WaitForExit);
    REQUIRE(pending.scores[1]);
    CHECK(pending.edges == 0);
    CHECK(pending.scores[1]->wait == 2'000 + DetourTiming::limits.release_margin);
    CHECK(r.held == saved);
    CHECK(r.evaluate(plan,Tail::Confirmed,0,pending.scores[1]->wait-1).action == Action::Continue);
    CHECK(r.evaluate(plan,Tail::Confirmed,0,0).action == Action::Continue);
    SECTION("State confirms departure") {
        r.held["L"].reached = 1;
        r.fleet.back().node = "E";
        CHECK(r.evaluate(plan).action == Action::ReplaceTail);
    }
    SECTION("Leading robot paused") { r.observations["L"].moving_order.reset(); }
    SECTION("Stale State") { r.observations["L"].fresh = false; }
    SECTION("Different map version") { ++r.observations["L"].moving_order->map_version; }
    SECTION("No confirmed exit") { r.observations["L"].confirmed_exit_edges = 0; }
    SECTION("Occupied after another owner's exit") { r.place("S","G",0); }
    SECTION("Cannot wait on this approach") { r.no_stop = "K"; }
    if (r.held.at("L").reached == 0) CHECK_FALSE(r.evaluate(plan).shortcut);
}

TEST_CASE("Following uses the last confirmed directed edge and a safe exit", "[route-continuation]") {
    // У B только два соседа. Это остановка за перекрёстком X.
    Road r(false);
    r.place("R","K",0);
    r.place("L","XBG",1);
    r.moving("L");
    const auto plan = r.path("KXBG",0);
    const auto before = r.evaluate(plan,Tail::Locked);
    CHECK(before.edges == 0); // Лидер в B. Нельзя ждать внутри X.
    r.fleet.back().node = "G";
    // После B добавляем выезд ведущего с пути следующего робота.
    r.link("GE");
    r.held["L"] = r.path("XBGE",2,"L");
    const auto after = r.evaluate(plan,Tail::Locked);
    CHECK(after.action == Action::Follow);
    CHECK(after.edges == 2);
    r.no_stop = "B";
    CHECK(r.evaluate(plan,Tail::Locked).edges == 0);
    r.follow = true;
    CHECK(r.evaluate(plan,Tail::Locked).edges == 2);
    r.observations["L"].fresh = false;
    CHECK(r.evaluate(plan,Tail::Locked).edges == 0);
    r.moving("L");
    r.held["L"].terminal_parking = true;
    r.held["L"].nodes.pop_back();
    r.held["L"].edges.pop_back();
    CHECK(r.evaluate(plan,Tail::Locked).edges == 0);
    r.held["L"] = r.path("DGE",1,"L");
    CHECK(r.evaluate(plan,Tail::Locked).edges == 0);
}

TEST_CASE("A returning robot cannot use the follower's protected route", "[route-continuation]") {
    Road r;
    r.link("KP"); r.link("PG");
    r.place("R","PK",1);
    const auto plan = r.path("PKXDG",1);
    REQUIRE(r.evaluate(plan).action == Action::ReplaceTail);
    r.place("L","UP",0); // Следующий уже получил право доехать до P.
    r.moving("L");
    const auto saved = r.held;
    const auto result = r.evaluate(plan);
    CHECK(result.action == Action::Continue);
    CHECK_FALSE(result.shortcut);
    CHECK(r.held == saved);
}

TEST_CASE("A review fails closed on a different step, prefix or invalid time", "[route-continuation]") {
    Road r;
    r.place("R","UPK",2);
    auto plan = r.path("UPKXDG",2);
    SECTION("Different step") { plan.key += "-retry"; }
    SECTION("Older map") { --plan.version; }
    SECTION("Prefix") { plan.edges[0] = 2; }
    SECTION("Stale position") { --plan.reached; }
    SECTION("Missing owner") { r.fleet.clear(); }
    SECTION("Two States for the same robot") { r.fleet.push_back(r.fleet.at(0)); }
    SECTION("Different node in the confirmed State") { r.fleet.at(0).node = "U"; }
    SECTION("Unknown dimensions") { r.fleet.front().radius.reset(); }
    SECTION("Bad edge") { plan.edges.back() = UINT32_MAX; }
    SECTION("Issued parking") { r.held["R"].terminal_parking = true; }
    const auto result = r.evaluate(plan);
    CHECK(result.action == Action::Recheck);
    CHECK(result.edges == 0);
    CHECK_FALSE(result.shortcut);
    CHECK(r.evaluate(plan,Tail::Review,kForever).action == Action::Recheck);
}

TEST_CASE("Travel reduces estimated waiting but does not postpone the original deadline",
          "[route-continuation]") {
    Road r;
    r.place("R","UP",0);
    r.place("L","BE",0);
    r.moving("L");
    const auto plan = r.path("UPKXDG",0);
    const auto left = 2'000 + DetourTiming::limits.release_margin;
    const auto move = r.evaluate(plan,Tail::Review,1'000,left);
    REQUIRE(move.shortcut);
    REQUIRE(move.scores[1]);
    CHECK(move.scores[1]->wait == left - 2'000); // 1 с до P, ещё 1 с от P до K.
    CHECK(move.action == Action::Approach);
    CHECK(move.edges == 1);
    CHECK_FALSE(r.evaluate(plan,Tail::Review,1'000,left - 1).shortcut);
    // Устаревший прогноз не заменяет State о выезде.
    r.observations["L"].progress = ForecastProgress{0,1.1};
    CHECK_FALSE(r.evaluate(plan,Tail::Review,1'000,left).shortcut);
}

TEST_CASE("A shorter route cannot cut a neighbour off from its next step", "[route-continuation]") {
    Road r;
    r.place("R","UPK",2);
    r.place("L","F",0);
    const auto plan = r.path("UPKXDG",2);
    REQUIRE(r.evaluate(plan).action == Action::ReplaceTail);
    const GrantWindow window(r.g,1);
    auto next = r.path("FB",0,"L");
    next.key = "next";
    r.exits.push_back({"L-step",next,false,{window,{},{},{}}});
    const auto result = r.evaluate(plan);
    CHECK_FALSE(result.shortcut);
    CHECK(result.action == Action::Continue);
}

TEST_CASE("The extra return must pay for its reversal", "[route-continuation]") {
    Road r;
    r.link("KP",2);
    r.link("PG",2);
    r.place("R","PK",1);
    // KXBG занимает 6 с, KPG — 4 с. Выигрыш равен цене возврата. Сохраняем путь.
    const auto plan = r.path("PKXBG",1);
    r.g.edges[r.g.edge_index.at("BG")].length = 3;
    CHECK(r.evaluate(plan).action == Action::Continue);
    r.g.edges[r.g.edge_index.at("BG")].length = 4;
    CHECK(r.evaluate(plan).action == Action::ReplaceTail);
}

TEST_CASE("Live review limits the ordinary grant and never rewrites an issued turn", "[route-review]") {
    Road r;
    r.place("R","UP",0);
    auto plan = r.path("UPKXDG",0);
    RouteReview review;
    auto& base = r.held.at("R");
    const auto issued = base;
    auto gate = GateResult{true,"",6};
    gate.free_nodes = 6;
    auto choice = r.evaluate(plan,Tail::Review,3000,3000,&review);
    REQUIRE(apply_continuation(choice,base,plan,gate));
    CHECK(gate.released_nodes == 3);
    CHECK(gate.free_nodes == 3);
    CHECK_FALSE(gate.detour);
    CHECK(base == issued);

    base = r.path("UPK",1);
    plan.reached = 1;
    r.fleet.front().node = "P";
    gate = GateResult{true,"",6};
    choice = r.evaluate(plan,Tail::Review,1000,3000,&review);
    REQUIRE(choice.action == Action::WaitForBoundary);
    REQUIRE(apply_continuation(choice,base,plan,gate));
    CHECK_FALSE(gate.granted);
    CHECK(gate.released_nodes == base.nodes.size());

    r.fleet.front().node = "K";
    base.reached = plan.reached = 2;
    gate = GateResult{true,"",6};
    choice = r.evaluate(plan,Tail::Confirmed,0,3000,&review);
    REQUIRE(choice.action == Action::ReplaceTail);
    REQUIRE(apply_continuation(choice,base,plan,gate));
    REQUIRE(gate.detour);
    CHECK(gate.branch_change);
    CHECK(gate.shorter_tail);
    CHECK(gate.detour->nodes == r.path("KXBG",0).nodes);
    CHECK(gate.released_nodes == base.nodes.size()+choice.edges);
    CHECK(base == r.path("UPK",2));
    CHECK(plan == r.path("UPKXDG",2));
}

TEST_CASE("A repeated State cannot reopen a wait at the same fork", "[route-review]") {
    using namespace std::chrono_literals;
    Road r;
    r.place("R","UP",0);
    r.place("L","BE",0);
    r.moving("L");
    RouteReview review;
    const auto start = RouteReview::Clock::time_point{};
    const auto budget = 2000 + DetourTiming::limits.release_margin + 500;
    const auto first = r.evaluate(r.path("UPKXDG",0),Tail::Review,1000,budget,&review,start);
    REQUIRE(first.action == Action::Approach);
    REQUIRE(first.waiting_for == "L");
    const auto deadline = start + std::chrono::milliseconds(budget);
    CHECK(review.deadline() == deadline);
    auto plan = r.path("UPKXDG",2);
    r.held["R"] = r.path("UPK",2);
    r.fleet.front().node = "K";
    const auto at = [&](auto elapsed) {
        return r.evaluate(plan,Tail::Confirmed,0,budget,&review,start+elapsed);
    };
    auto gate = GateResult{true,"",6};
    const auto pending = at(500ms);
    REQUIRE(pending.action == Action::WaitForExit);
    REQUIRE(apply_continuation(pending,r.held.at("R"),plan,gate));
    CHECK_FALSE(gate.granted);
    CHECK(gate.blocking_robot == "L");
    CHECK(at(501ms).action == Action::Continue);
    CHECK(at(1s).action == Action::Continue);
    CHECK(review.deadline() == deadline);
    SECTION("A new step has its own budget") {
        r.held["R"].key = plan.key = "R-next";
        CHECK(at(2s).action == Action::WaitForExit);
        CHECK(review.deadline() == deadline+2s);
    }
    SECTION("The forecast expires but a real release is still useful") {
        r.fleet.back().node = "E";
        r.held["L"].reached = 1;
        CHECK(at(4s).action == Action::ReplaceTail);
    }
}

TEST_CASE("The grant gate keeps its own restrictions on a short branch", "[route-review]") {
    Road r;
    r.place("R","UPK",2);
    auto plan = r.path("UPKXDG",2);
    auto choice = r.evaluate(plan);
    REQUIRE(choice.action == Action::ReplaceTail);
    auto gate = GateResult{true,"keep",6};
    SECTION("Other grant") { gate.detour = *choice.shortcut; }
    SECTION("Wait already accepted") { gate.wait.emplace(); }
    SECTION("First approach") { gate.first_approach = true; }
    SECTION("Review at the fork") { gate.review_at_fork = true; }
    SECTION("Invalid gate") { gate.granted = false; }
    SECTION("Another goal") { plan.nodes.back() = r.node('F'); }
    SECTION("Other prefix") { plan.edges.front() = 3; }
    SECTION("Other revision of the map") { ++plan.version; }
    SECTION("Still in motion") { r.held["R"].reached = plan.reached = 1; }
    SECTION("Unconfirmed exit") { choice.waiting_for = "L"; }
    CHECK_FALSE(apply_continuation(choice,r.held.at("R"),plan,gate));
    CHECK(gate.reason == "keep");
    CHECK(gate.released_nodes == 6);
}

TEST_CASE("A short turn needs both a safe stop and permission to exit", "[route-review]") {
    Road r;
    r.place("R","UPK",2);
    const auto choice = r.evaluate(r.path("UPKXDG",2));
    REQUIRE(choice.shortcut);
    const GrantWindow window(r.g,1);
    const auto allowed = [&](std::size_t clear, bool admission) {
        return usable_turn(window,r.held.at("R"),*choice.shortcut,clear,0,[](auto){return true;},
            [](auto){return false;},[&](auto){ return admission; });
    };
    CHECK(allowed(choice.edges,true));
    CHECK_FALSE(allowed(0,true));
    CHECK_FALSE(allowed(choice.edges,false));
    CHECK_FALSE(allowed(choice.shortcut->edges.size()+1,true));
}

TEST_CASE("Saved B15 and A keep each issued edge at the fork and behind the leader",
          "[route-continuation][continuation-replay][decision-replay][route-review][traffic-decision]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto map = replay::json::parse(std::ifstream(dir/"v10_fork_followers.json")).at("map");
    const auto graph = replay::read_map(map);
    const auto speed = map.at("speed").get<double>();
    GrantWindow window(graph,speed);
    routing::Router router(graph,speed);
    const auto rows = replay::json::parse(std::ifstream(dir/"v10_continuation.json"));
    REQUIRE(rows.size() == 7);
    std::map<std::string,RouteReview> reviews;
    std::map<std::string,RouteReview> planner_reviews;
    const TimedDetourPlanner timed(graph,speed);
    for (const auto& f : rows) {
        const auto line = f.at("line").get<int>();
        CAPTURE(line);
        const auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
        std::map<std::string,ProtectedRoute> held;
        for (auto& b : f.at("held").get<std::vector<ProtectedRoute>>()) held.emplace(b.robot,b);
        const auto plan = f.at("wanted").get<ProtectedRoute>();
        const auto& base = held.at(plan.robot);
        const auto moving = base.reached < base.edges.size();
        const auto can_stop = [&](const auto& path, auto i, auto) {
            // Конец старой base уже выдан. Для новых остановок берём только записанные проверки.
            return i == base.edges.size() || f.at("can_wait").value(std::to_string(path.nodes[i]),false);
        };
        const auto follow = [&](const auto& path, std::size_t i) {
            if (!i || i+1 >= path.nodes.size() || !f.contains("following_stops")) return false;
            const auto key = std::format("{}/{}/{}",path.nodes[i-1],path.nodes[i],path.nodes[i+1]);
            return f.at("following_stops").value(key,false);
        };
        const auto observe = [&](const auto& p) {
            return f.at("observations").contains(p.robot) ? replay::read_motion(f,p) : DetourObservation{};
        };
        const auto saved = held;
        const auto mode = f.at("run")=="A" ? Tail::Locked : moving ? Tail::Review : Tail::Confirmed;
        const RouteScene scene{graph,router,window,fleet,held,{},can_stop};
        std::vector<PassageRoute> plans;
        for (const auto& [id, saved_base] : held)
            plans.push_back({saved_base, id == plan.robot ? plan : saved_base});
        const ContinuationRequest request{plan,mode,f.at("remaining").get<Time>(),
                                          DetourTiming::max_exit_wait,observe,follow,plans};
        const auto answer = reviews[plan.key].evaluate(scene,request,{});
        CHECK(review_continuation(scene,request).action == answer.action);
        const auto routes = f.at("held").get<std::vector<ProtectedRoute>>();
        const auto may_wait = [&](auto node){return f.at("can_wait").value(std::to_string(node),false);};
        auto gate = FixedRouteGate{}.plan_extension(graph,fleet,routes,plan,may_wait,nullptr,nullptr,
            false,&window,false,[&](auto i){return follow(plan,i);});
        auto original = gate;
        const bool applied = apply_continuation(answer,base,plan,gate);
        // Эталон выше задаёт режим явно. Здесь его выбирает рабочий планировщик.
        // Фиксируем свободную встречную очередь. Сравниваем только выбор одного робота.
        const DetourTiming timing{timed,observe,{},nullptr,[](auto) { return false; }};
        ContinuationPlanner planner({base,plan,held,timing,true,!moving,f.at("run")=="B15",false});
        auto actual = original;
        const auto evaluate = [&](Tail selected, const routing::Route* proposed) {
            CHECK(selected == mode);
            CHECK_FALSE(proposed);
            auto input = request;
            input.tail = selected;
            return planner_reviews[plan.key].evaluate(scene,input,{});
        };
        REQUIRE(planner.prepare(evaluate) != ContinuationPlanner::Check::Recheck);
        REQUIRE(planner.review(actual,false,evaluate));
        CHECK(planner.applied() == applied);
        CHECK(replay::gate_record(actual,{}) == replay::gate_record(gate,{}));
        if (applied) {
            CHECK(planner.choice().action == answer.action);
            CHECK(planner.choice().edges == answer.edges);
        }
        const auto record = replay::continuation_record(answer,original,applied,{});
        if (applied) {
            replay::replay_continuation(graph,fleet,routes,base,plan,record,{},original);
            CHECK(replay::gate_record(original,{}) == replay::gate_record(gate,{}));
        }
        CAPTURE(static_cast<int>(answer.action),answer.edges,gate.granted,gate.free_nodes,gate.reason);
        CHECK(held == saved);
        if (f.at("run")=="B15") {
            REQUIRE(applied);
            CHECK(gate.granted == !moving);
            CHECK(gate.released_nodes == base.nodes.size()+answer.edges);
            CHECK(gate.detour.has_value() == !moving);
            REQUIRE(answer.shortcut);
            const auto& path = answer.shortcut->nodes;
            REQUIRE(path.size() >= 4);
            CHECK(graph.nodes[path[0]].id == "n080");
            CHECK(graph.nodes[path[1]].id == "n081");
            CHECK(graph.nodes[path[2]].id == "n045");
            CHECK(graph.nodes[path[3]].id == "n044");
            CHECK(path.back() == plan.nodes.back());
            REQUIRE(answer.scores[0]);
            REQUIRE(answer.scores[1]);
            CHECK(answer.scores[1]->drive < answer.scores[0]->drive);
            CHECK(answer.action == (moving ? Action::WaitForBoundary : Action::ReplaceTail));
            CHECK(answer.edges == (moving ? 0 : 3));
        } else if (line==665 || line==912) {
            CHECK_FALSE(applied);
            CHECK_FALSE(gate.granted);
            CHECK(answer.action == Action::WaitForExit);
            CHECK(answer.edges == 0);
        } else {
            REQUIRE(applied);
            CHECK(gate.granted);
            CHECK(gate.released_nodes == base.nodes.size()+2);
            CHECK_FALSE(gate.detour);
            CHECK(answer.action == Action::Follow);
            REQUIRE(answer.edges == 2);
            const auto at=base.edges.size();
            CHECK(graph.nodes.at(plan.nodes[at]).id == "n018");
            CHECK(graph.nodes.at(plan.nodes[at+1]).id == "n007");
            CHECK(graph.nodes.at(plan.nodes[at+2]).id == "n050");
        }
    }
}

TEST_CASE("One fork before and after the robot confirms its stop", "[traffic-decision][route-review]") {
    Road r;
    r.place("R","UP",0);
    using Decision = TrafficDecision::Action;
    using Check = ContinuationPlanner::Check;
    RouteReview memory;
    TimedDetourPlanner timed(r.g,1.);
    const DetourTiming timing{timed, {}, {}, nullptr, [](auto) { return false; }};
    const auto run = [&](bool confirmed, Time eta) {
        const auto& base = r.held.at("R");
        const auto path = r.path("UPKXDG",base.reached);
        const auto held = r.held;
        ContinuationPlanner p({base,path,r.held,timing,true,confirmed,true,false});
        const auto check = [&](Tail mode, const routing::Route* detour) {
            REQUIRE_FALSE(detour);
            REQUIRE(mode == (confirmed ? Tail::Confirmed : Tail::Review));
            return r.evaluate(path,mode,eta,3000,&memory);
        };
        REQUIRE(p.prepare(check)==Check::Compare);
        GateResult gate{.granted=true,.released_nodes=6,.free_nodes=6};
        REQUIRE(p.review(gate,false,check));
        CHECK(r.held==held);
        const auto stop = p.stop(memory.deadline());
        const auto decision = stop ? *stop : p.decide(gate);
        CHECK(decision.edges + base.nodes.size()==gate.released_nodes);
        if (confirmed) {
            REQUIRE(gate.detour);
            CHECK(gate.detour->nodes==r.path("KXBG",0).nodes);
        } else CHECK_FALSE(gate.detour);
        return decision;
    };
    // Есть общий участок до K. Подъезжаем к нему по прежнему пути.
    const auto approach=run(false,3000);
    CHECK(approach.action==Decision::Approach);
    CHECK(approach.edges==1);
    CHECK_FALSE(approach.replace_tail);
    r.held["R"]=r.path("UPK",1);
    r.fleet.front().node="P";
    // Разрешение до K уже выдано. До подтверждения K поворот не меняем.
    const auto wait=run(false,1000);
    CHECK(wait.action==Decision::Wait);
    CHECK(wait.reason==TrafficDecision::Reason::Boundary);
    CHECK_FALSE(wait.replace_tail);
    r.held["R"].reached=2;
    r.fleet.front().node="K";
    const auto turn=run(true,0);
    CHECK(turn.action==Decision::Detour);
    CHECK(turn.replace_tail);
    CHECK(turn.edges>=2);
}

TEST_CASE("An issued turn stays in the base even when a shorter route exists behind it",
          "[traffic-decision][route-review]") {
    Road r;
    r.place("R","UPKXD",0);
    const auto path=r.path("UPKXDG",0);
    const auto before=r.held;
    TimedDetourPlanner timed(r.g,1.);
    const DetourTiming timing{timed, {}, {}, nullptr, [](auto){return false;}};
    ContinuationPlanner p({r.held.at("R"),path,r.held,timing,true,false,true,false});
    const auto evaluate=[&](Tail mode,auto){ return r.evaluate(path,mode,2000); };
    REQUIRE(p.prepare(evaluate)==ContinuationPlanner::Check::Compare);
    GateResult gate{.granted=true,.released_nodes=6};
    REQUIRE(p.review(gate,false,evaluate));
    const auto decision=p.decide(gate);
    CHECK(decision.action==TrafficDecision::Action::Extend);
    CHECK(decision.edges==1);
    CHECK_FALSE(decision.replace_tail);
    CHECK_FALSE(gate.detour);
    CHECK(r.held==before);
}
} // namespace

TEST_CASE("A claim beyond the fork does not force the moving robot into the longer branch",
          "[route-request][route-continuation][traffic-decision]") {
    Road r;
    r.place("R", "UP", 0);
    const auto plan = r.path("UPKXDG", 0);
    const auto original = r.held;
    const auto& base = r.held.at("R");
    TimedDetourPlanner timed{r.g, 1.};
    std::string opposing = "D";
    bool grouped = false;
    bool expect_approach = false;
    SECTION("only the old branch has an opposing request") { expect_approach = true; }
    SECTION("opponent on the common path") { opposing = "K"; }
    SECTION("both branches contested") { opposing = "DB"; }
    SECTION("only the shortcut contested") { opposing = "B"; }
    SECTION("the group already made a decision") { grouped = true; }
    SECTION("no safe common stop") { r.no_stop = "K"; }
    const auto contested = [&](std::span<const std::uint32_t> path) {
        return std::ranges::any_of(path, [&](auto n) {
            return opposing.find(r.g.nodes[n].id) != std::string::npos;
        });
    };
    DetourTiming timing{timed, {}, {}, nullptr, contested};
    ContinuationPlanner planner({base, plan, r.held, timing, true, false, true, false});
    const auto evaluate = [&](auto mode, auto offered) {
        REQUIRE(mode == Tail::Review);
        REQUIRE_FALSE(offered);
        return r.evaluate(plan, mode, 3'000);
    };
    REQUIRE(planner.prepare(evaluate) == ContinuationPlanner::Check::Compare);
    auto gate = GateResult{true, "", plan.nodes.size()};
    REQUIRE(planner.review(gate, grouped, evaluate));
    CHECK(planner.applied() == expect_approach);
    CHECK_FALSE(gate.detour);
    CHECK_FALSE(planner.decide(gate).replace_tail);
    CHECK(gate.released_nodes == (expect_approach ? base.nodes.size() + 1 : plan.nodes.size()));
    CHECK(r.held == original);
}
