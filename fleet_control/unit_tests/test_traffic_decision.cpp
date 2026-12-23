#include "traffic/TrafficDecision.hpp"
#include <catch2/catch_test_macros.hpp>

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using Planner = ContinuationPlanner;
using Tail = Planner::Tail;
using Action = TrafficDecision::Action;
using Reason = TrafficDecision::Reason;
using Choice = RouteContinuation::Action;

struct Trial {
    Graph graph{.map_id="floor", .version=1};
    TimedDetourPlanner timed{graph, 1.0};
    RouteReview::Clock::time_point now{10s};
    DetourTiming timing{timed, {}, now, nullptr, [](auto) { return false; }};
    const ProtectedRoute base{"R","work/0/s0","floor",1,{0,1},{0},1};
    const ProtectedRoute plan{"R","work/0/s0","floor",1,{0,1,2,3,4},{0,1,2,3},1};
    Planner::Routes held{{"R",base},{"L",{"L","lead/0/s0","floor",1,{3,7},{7},0}}};
    routing::Route via{{1,5,4},{4,5},2.0};
    GateResult direct{.granted=true, .released_nodes=5, .free_nodes=5};
    Planner::Input input{base, plan, held, timing, true, true, true, false};
    RouteContinuation shortcut(Tail mode, const routing::Route* offered) {
        REQUIRE(mode == Tail::Confirmed);
        REQUIRE_FALSE(offered);
        return {.action=Choice::ReplaceTail,.edges=2,.shortcut=via};
    }
};

TEST_CASE("A single robot cannot override the passage order", "[traffic-decision]") {
    Trial t;
    unsigned calls=0;
    const auto choose=[&](auto mode, auto path) { ++calls; return t.shortcut(mode,path); };
    SECTION("A new opposing request protects the branch before the turn") {
        unsigned checks=0;
        t.timing.ready_opposing=[&](auto nodes) { ++checks; return nodes[1]==5; };
        Planner p(t.input);
        CHECK(p.prepare(choose)==Planner::Check::Compare);
        REQUIRE(p.review(t.direct,false,choose));
        CHECK(checks==2);
        CHECK_FALSE(p.applied());
        CHECK(p.decide(t.direct).action==Action::Extend);
        CHECK_FALSE(t.direct.detour);
    }
    SECTION("A group selected for the new path restores the initial check") {
        Planner p(t.input);
        REQUIRE(p.review(t.direct,false,choose));
        REQUIRE(p.applied());
        REQUIRE(t.direct.detour);
        CHECK(p.decide(t.direct).replace_tail);
        p.keep_group_route(t.direct);
        CHECK_FALSE(p.applied());
        CHECK_FALSE(t.direct.detour);
        CHECK(p.decide(t.direct).edges==3);
        CHECK(t.held.at("R")==t.base);
    }
    SECTION("A prior order, local departure and existing group all skip independent routing") {
        for(int i=0;i<3;++i) {
            t.input.independent=i!=0;
            t.input.local_departure=i==1;
            Planner p(t.input);
            REQUIRE(p.review(t.direct,i==2,choose));
            CHECK_FALSE(p.applied());
            CHECK(p.decide(t.direct).action==Action::Extend);
        }
        CHECK(calls==0);
    }
    SECTION("An unusable turn releases the review but preserves its evidence") {
        Planner p(t.input);
        REQUIRE(p.review(t.direct,false,choose));
        p.discard_turn();
        CHECK_FALSE(p.applied());
        CHECK(p.choice().action==Choice::ReplaceTail);
        CHECK_FALSE(p.stop({}));
    }
}

TEST_CASE("Missing input forces a new calculation, never a new grant", "[traffic-decision]") {
    Trial t;
    const auto missing=[](Tail,auto){ return RouteContinuation{}; };
    SECTION("Moving without a matching revision") {
        t.input.at_boundary=false;
        Planner p(t.input);
        REQUIRE(p.prepare(missing)==Planner::Check::Recheck);
    }
    SECTION("Incomplete scene at a stop") {
        Planner p(t.input);
        CHECK_FALSE(p.review(t.direct,false,missing));
        CHECK_FALSE(p.applied());
    }
    SECTION("Comparison completed without a safe winner") {
        Planner p(t.input);
        REQUIRE(p.review(t.direct,false,[](auto,auto) {
            return RouteContinuation{.passage=PassageChoice{}};
        }));
        const auto stop=p.stop({});
        REQUIRE(stop);
        CHECK(stop->action==Action::Recheck);
        CHECK(stop->edges==0);
    }
}

TEST_CASE("Try a transit yield only at a confirmed stop and keep the fallback", "[traffic-decision]") {
    Trial t;
    GateResult alternative{.granted=true,.released_nodes=4,.detour=t.via,.blocking_robot="idle"};
    const auto old=t.held;
    Planner p(t.input);
    CHECK(p.decide(alternative).action==Action::RequestYield);
    CHECK(p.decide(alternative).peer=="idle");
    const auto fallback=p.travel(alternative);
    CHECK(fallback.action==Action::Detour);
    CHECK(fallback.edges==2);
    CHECK(fallback.replace_tail);
    GateResult blocked{.blocking_robot="idle"};
    CHECK(p.decide(blocked).action==Action::RequestYield);
    CHECK(p.travel(blocked).action==Action::Wait);
    CHECK(p.travel(blocked).edges==0);
    t.direct.blocking_robot="idle";
    CHECK(p.decide(t.direct).action==Action::Extend);
    CHECK(p.request_yield(t.direct,0));
    CHECK_FALSE(p.request_yield(t.direct,1));
    t.direct.blocking_robot="L";
    CHECK_FALSE(p.request_yield(t.direct,0));
    t.input.at_boundary=false;
    CHECK(Planner(t.input).decide(blocked).action==Action::Wait);
    CHECK(t.held==old);
}

TEST_CASE("Observe the original wakeup deadline without releasing the blocker", "[traffic-decision]") {
    Trial t;
    const auto end=t.now+2s;
    GateResult g;
    auto& w=g.wait.emplace();
    w.blocker="L";
    w.blocker_key=t.held.at("L").key;
    w.blocker_order=DetourOrder{1,1};
    w.confirmed_exit=true;
    w.until=end;
    Planner p(t.input);
    const auto wait=p.decide(g);
    CHECK(wait.action==Action::Wait);
    CHECK(wait.peer=="L");
    CHECK(wait.until==end);
    w.review=DetourStateReview{42,t.now+500ms};
    CHECK(p.decide(g).until==w.review->until);
    t.timing.tick+=500ms;
    CHECK(p.decide(g).until==end);
    w.blocker_key="changed";
    CHECK_FALSE(p.decide(g).until);
    w.blocker_key=t.held.at("L").key;
    t.timing.tick=end;
    CHECK_FALSE(p.decide(g).until);
    CHECK(p.decide(g).action==Action::Wait);
    CHECK_FALSE(p.request_yield(g));
}

TEST_CASE("A live preceding route permits only the checked following approach", "[traffic-decision]") {
    Trial t;
    t.input.on_detour=false;
    t.direct.blocking_robot="L";
    t.direct.free_nodes=4;
    unsigned calls=0;
    const auto follow=[&](Tail mode,auto){
        ++calls;
        CHECK(mode==Tail::Locked);
        return RouteContinuation{.action=Choice::Follow,.edges=1};
    };
    SECTION("Shorten the proposed base to the approach") {
        Planner p(t.input);
        REQUIRE(p.review(t.direct,false,follow));
        CHECK(calls==1);
        const auto decision=p.decide(t.direct);
        CHECK(decision.action==Action::Approach);
        CHECK(decision.reason==Reason::Following);
        CHECK(decision.edges==1);
        CHECK_FALSE(decision.replace_tail);
    }
    SECTION("No grant yet, preserve the following candidate for the queue") {
        t.direct.granted=false;
        Planner p(t.input);
        REQUIRE(p.review(t.direct,false,follow));
        CHECK_FALSE(p.applied());
        CHECK(p.following_edges(t.direct)==1);
    }
    SECTION("No leader, do not claim a following approach") {
        t.held.erase("L");
        Planner p(t.input);
        REQUIRE(p.review(t.direct,false,follow));
        CHECK(calls==0);
        CHECK(p.following_edges(t.direct)==0);
    }
}
} // namespace
