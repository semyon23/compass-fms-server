#include "assignment/AssignmentChoice.hpp"
#include "fms_types.pb.h"

#include <catch2/catch_test_macros.hpp>
#include <array>
#include <chrono>
#include <limits>
#include <vector>

namespace {
using namespace assignment;
using namespace std::chrono_literals;
using Action = AssignmentChoice::Action;
using Reason = AssignmentChoice::Reason;
using Result = traffic::PassageOption::Result;

// Свободный R стоит в A. P заканчивает предыдущую миссию в B.
// Старшей нужен B, вторая может начаться в A. Здесь проверяем выбор
// по уже рассчитанным оценкам. Реальный расчёт проверяют кадры B17 и A.
struct Round {
    Graph graph{.map_id="floor", .version=1};
    Mission head{.id="first", .map_id="floor", .steps={{"B"},{"C"}}};
    Mission other{.id="other", .map_id="floor", .steps={{"A"},{"C"}}, .created_at_ms=1};
    std::array<Mission*, 2> queue{&head, &other};
    ReadyTurns turns;
    fms::v1::RobotStatus state;
    ArrivalWait::Time now{};
    std::vector<AssignmentOffer> offers;

    Round() {
        graph.nodes = {{"A"}, {"B"}, {"C"}};
        graph.node_index = {{"A", 0}, {"B", 1}, {"C", 2}};
        graph.edges = {{"AB",0,1,20.}, {"BC",1,2,2.}};
        graph.edge_index = {{"AB",0},{"BC",1}};
        state.set_robot_id("P");
        state.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
        state.set_operating_mode(fms::v1::OPERATING_MODE_AUTOMATIC);
        state.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
        state.set_localized(true);
        state.mutable_pose()->set_map_id("floor");
        state.set_driving(true);
        state.mutable_observed_order()->set_order_id("previous-s1");
        state.mutable_observed_order()->set_update_id(4);
        CandidateEvaluation path{Availability::Idle, {{0,1},{0},20.}, 20., {}};
        path.same_goal.emplace("P", traffic::PassageClaim::Base);
        path.departure.emplace().result = Result::UnknownExit;
        offers.push_back({head, {"R",0}, path});
        offers.push_back({head, {"P",1,5.}, {Availability::Finishing, {{1},{}}, 0., 5.}, &state});
    }

    void add_local() {
        offers.push_back({other, {"R",0}, {Availability::Idle, {{0},{}}, 0., 0.}});
    }

    void open() {
        auto& e = offers.front().evaluation;
        e.arrival_seconds = 20.;
        e.departure->result = Result::Drive;
        e.departure->clear = e.departure->edges = 1;
    }

    AssignmentChoice choose(const ArrivalWait* previous = nullptr) const {
        routing::Router router(graph, 1.);
        if (previous)
            return choose_assignment(graph, router, queue, turns, offers, now,
                                     PendingArrival{head, *previous, &state});
        return choose_assignment(graph, router, queue, turns, offers, now);
    }
};

TEST_CASE("A nearby finish must save both time and empty travel", "[release-assignment][assignment-choice]") {
    Round s;
    s.open();
    s.graph.nodes.push_back({"D"});
    s.graph.node_index.emplace("D", 3);
    s.graph.edges.push_back({"DB", 3, 1, 5.});
    s.graph.edge_index.emplace("DB", 2);
    s.offers[0].evaluation.same_goal.clear();
    auto& p = s.offers[1];
    p.start.node = 3;
    p.evaluation = {Availability::LastEdge, {{3,1},{2},5.}, 5., 10.};
    routing::Router router(s.graph, 1.);
    const auto choose = [&] {
        return choose_assignment(s.graph, router, std::span(s.queue).first(1), s.turns, s.offers, s.now);
    };
    const auto first = choose();
    REQUIRE(first.wait);
    CHECK(first.reason == Reason::FinishNearby);
    CHECK(first.wait->deadline == s.now + 8s);
    CHECK_FALSE(first.selected);
    SECTION("same time including the margin") {
        p.evaluation.approach.seconds = 12.;
        p.evaluation.arrival_seconds = 17.;
    }
    SECTION("same distance") { p.evaluation.empty_metres = 20.; }
    SECTION("not the last edge") { p.evaluation.availability = Availability::Finishing; }
    SECTION("unknown arrival of the moving robot") { p.evaluation.arrival_seconds.reset(); }
    SECTION("unknown access for the idle robot") { s.offers[0].evaluation.arrival_seconds.reset(); }
    SECTION("bad cost") { p.evaluation.approach.seconds = std::numeric_limits<double>::quiet_NaN(); }
    SECTION("a protected turn") { s.turns.overtaken(s.head); }
    SECTION("a high priority move") { s.head.priority = 2; }
    SECTION("stopped by an obstacle") { s.state.set_driving(false); }
    SECTION("off line") { s.state.set_connection(fms::v1::CONNECTION_STATE_OFFLINE); }
    SECTION("the actual approach is blocked once the previous order closes") {
        s.state.set_driving(false);
        auto e = s.offers.front().evaluation;
        e.approach = {{3,1},{2},5.};
        e.arrival_seconds.reset();
        e.empty_metres = 5.;
        e.departure->result = Result::UnknownExit;
        s.offers.pop_back();
        s.offers.push_back({s.head, {"P",3}, e});
        const auto choice = choose_assignment(s.graph, router, std::span(s.queue).first(1),
            s.turns, s.offers, s.now + 100ms, PendingArrival{s.head, *first.wait, &s.state});
        CHECK_FALSE(choice.wait);
        CHECK(choice.selected == 0);
        return;
    }
    SECTION("a shorter trip by another idle robot") {
        auto e = s.offers.front().evaluation;
        e.approach = {{3,1},{2},5.};
        e.arrival_seconds = e.empty_metres = 5.;
        s.offers.push_back({s.head, {"closer",3}, e});
        const auto choice = choose_assignment(s.graph, router, std::span(s.queue).first(1),
            s.turns, s.offers, s.now + 100ms, PendingArrival{s.head, *first.wait, &s.state});
        CHECK_FALSE(choice.wait);
        CHECK(choice.selected == 2);
        return;
    }
    SECTION("equal forecasts are independent of input order") {
        auto q = s.state;
        q.set_robot_id("Q");
        AssignmentOffer alternative{s.head, {"Q",3,5.}, p.evaluation, &q};
        s.offers.push_back(alternative);
        const auto check_first = [&] {
            const auto choice = choose();
            REQUIRE(choice.wait);
            CHECK(choice.wait->robot == "P");
        };
        check_first();
        const auto other = s.offers[1];
        s.offers.pop_back();
        s.offers.pop_back();
        s.offers.push_back(alternative);
        s.offers.push_back(other);
        check_first();
        return;
    }
    const auto choice = choose();
    CHECK_FALSE(choice.wait);
    CHECK(choice.action == Action::StartHead);
    CHECK(choice.selected == 0);
}

TEST_CASE("Only a free robot can start a job and a forecast expires once", "[assignment-choice]") {
    Round s;
    const auto pending = s.choose();
    REQUIRE(pending.action == Action::WaitForArrival);
    CHECK(pending.reason == Reason::FinishOnSite);
    REQUIRE(pending.wait);
    CHECK_FALSE(pending.selected);
    CHECK(pending.wait->deadline == s.now + 8s);
    const auto original = pending.wait->deadline;
    SECTION("same State, one millisecond remains") {
        s.now = original - 1ms;
        const auto repeated = s.choose(&*pending.wait);
        REQUIRE(repeated.wait);
        CHECK(repeated.wait->deadline == original);
        return;
    }
    SECTION("original deadline reached") { s.now = original; }
    SECTION("pause") { s.state.set_paused(true); }
    SECTION("lost connection") { s.state.clear_connection(); }
    SECTION("different order") { s.state.mutable_observed_order()->set_order_id("new"); }
    SECTION("different revision") { s.state.mutable_observed_order()->set_update_id(5); }
    SECTION("different map version") { ++s.graph.version; }
    SECTION("last State is invalid") { s.state.set_localized(false); }
    SECTION("head becomes protected") { s.turns.overtaken(s.head); }
    SECTION("a clear approach appeared") { s.open(); }
    const auto next = s.choose(&*pending.wait);
    CHECK_FALSE(next.wait);
    CHECK(next.action == Action::StartHead);
    CHECK(next.selected == 0);
    CHECK(pending.wait->deadline == original);
    CHECK(s.head.state == "QUEUED");
    CHECK(s.head.robot_id.empty());
}

TEST_CASE("State can precede progress without renewing the deadline", "[assignment-choice]") {
    Round s;
    const auto held = s.choose();
    REQUIRE(held.wait);
    s.offers.pop_back();
    s.state.set_driving(false);
    s.now += 1s;
    const auto sync = s.choose(&*held.wait);
    REQUIRE(sync.wait);
    CHECK(sync.wait->deadline == held.wait->deadline);
    CHECK(sync.wait->sync_until == s.now + 500ms);
    s.now += 499ms;
    const auto repeat = s.choose(&*sync.wait);
    REQUIRE(repeat.wait);
    CHECK(repeat.wait->sync_until == sync.wait->sync_until);
    s.now += 1ms;
    CHECK(s.choose(&*repeat.wait).action == Action::StartHead);
    routing::Router router(s.graph, 1.);
    const PendingArrival missing{s.head, *held.wait, nullptr};
    CHECK_FALSE(choose_assignment(s.graph, router, s.queue, s.turns, s.offers, s.now, missing).wait);
    const PendingArrival wrong{s.other, *held.wait, &s.state};
    CHECK_FALSE(choose_assignment(s.graph, router, s.queue, s.turns, s.offers, s.now, wrong).wait);
}

TEST_CASE("An unconfirmed arrival cannot extend or justify a hold", "[assignment-choice]") {
    Round s;
    auto& incoming = s.offers[1];
    SECTION("only horizon") { s.offers[0].evaluation.same_goal.at("P") = traffic::PassageClaim::Horizon; }
    SECTION("no matching goal") { s.offers[0].evaluation.same_goal.clear(); }
    SECTION("the other robot must travel from its finish") { incoming.evaluation.empty_metres = 1.; }
    SECTION("unknown ETA") { incoming.evaluation.arrival_seconds.reset(); }
    SECTION("an extra second exceeds the existing budget") {
        incoming.start.edge_seconds = 13.;
        incoming.evaluation.arrival_seconds = 13.;
    }
    SECTION("the upper bound includes the margin") {
        incoming.start.edge_seconds = 12.;
        incoming.evaluation.arrival_seconds = 12.;
        const auto choice = s.choose();
        REQUIRE(choice.wait);
        CHECK(choice.wait->deadline == s.now + 15s);
        return;
    }
    SECTION("same arrival time as the empty trip") { s.graph.edges[0].length = 8.; }
    SECTION("manual destination") {
        s.head.requested_robot_id = "R";
        CHECK_FALSE(s.choose().selected);
        CHECK(s.choose().reason == Reason::Ineligible);
        return;
    }
    SECTION("urgent mission") { s.head.priority = 2; }
    SECTION("a state from another robot") { s.state.set_robot_id("someone"); }
    SECTION("no IDLE robot") {
        s.offers[0].evaluation.availability = Availability::Finishing;
        const auto choice = s.choose();
        CHECK(choice.action == Action::Recheck);
        CHECK(choice.reason == Reason::NoIdleCandidate);
        CHECK_FALSE(choice.selected);
        CHECK_FALSE(choice.wait);
        return;
    }
    const auto choice = s.choose();
    CHECK(choice.action == Action::StartHead);
    CHECK(choice.selected == 0);
    CHECK_FALSE(choice.wait);
}

TEST_CASE("The queue can use a separate ready start without losing seniority", "[assignment-choice]") {
    Round s;
    s.add_local();
    SECTION("keep working during a possible forecast") {
        const auto choice = s.choose();
        CHECK(choice.action == Action::StartOther);
        CHECK(choice.selected == 2);
        CHECK_FALSE(choice.wait);
        CHECK_FALSE(choice.counted_overtake);
    }
    SECTION("a clear older mission retains its next turn") {
        s.open();
        const auto choice = s.choose();
        REQUIRE(choice.counted_overtake);
        CHECK(choice.action == Action::StartOther);
        CHECK(s.turns.get(s.head) == Turn::Normal);
        s.turns.overtaken(s.head);
        CHECK(s.choose().selected == 0);
        s.turns.keep_next(s.head);
        CHECK(s.choose().selected == 0);
    }
    SECTION("no safe stop for the older mission") {
        auto& departure = *s.offers[0].evaluation.departure;
        departure.result = Result::NoStop;
        departure.clear = 1;
        CHECK(s.choose().selected == 2);
        CHECK(s.choose().counted_overtake);
        departure.clear = 0;
        CHECK_FALSE(s.choose().counted_overtake);
    }
    SECTION("a lower priority or another batch cannot overtake") {
        s.other.priority = 0;
        CHECK(s.choose().action == Action::WaitForArrival);
        s.other.priority = 1;
        s.other.created_at_ms = kReadyMissionAgeGapMs + 1;
        CHECK(s.choose().action == Action::WaitForArrival);
    }
    SECTION("manual starts and dependencies retain their own admission rules") {
        s.other.requested_robot_id = "R";
        CHECK(s.choose().action == Action::WaitForArrival);
        s.other.requested_robot_id.clear();
        s.other.steps.front().after_drop_mission_id = "earlier";
        CHECK(s.choose().action == Action::WaitForArrival);
    }
}

TEST_CASE("Preserve active exits and choose a deterministic free robot", "[assignment-choice]") {
    Round s;
    s.offers.pop_back();
    s.open();
    SECTION("do not take a ready exit") {
        s.offers[0].evaluation.departure->delayed.insert("other");
        CHECK(s.choose().action == Action::Recheck);
        CHECK(s.choose().reason == Reason::BlockedDeparture);
        s.add_local();
        CHECK(s.choose().action == Action::StartOther);
    }
    SECTION("a prior grant blocks the only departure") {
        s.offers[0].evaluation.departure->result = Result::PriorGrant;
        CHECK(s.choose().action == Action::Recheck);
    }
    SECTION("unknown time cannot beat the head") {
        s.offers.push_back({s.other, {"S",0}, s.offers[0].evaluation});
        s.offers.back().evaluation.departure->result = Result::UnknownExit;
        s.offers.back().evaluation.arrival_seconds.reset();
        CHECK(s.choose().selected == 0);
        CHECK(s.choose().reason == Reason::QueueOrder);
    }
    SECTION("invalid estimates and missing starts") {
        s.offers[0].evaluation.arrival_seconds = std::numeric_limits<double>::quiet_NaN();
        CHECK_FALSE(s.choose().selected);
        s.offers.clear();
        CHECK_FALSE(s.choose().selected);
    }
    SECTION("time first, then empty metres, then stable ID") {
        s.offers.push_back({s.head, {"Q",0}, s.offers[0].evaluation});
        CHECK(s.choose().selected == 1);
        s.offers.back().evaluation.empty_metres = 21.;
        CHECK(s.choose().selected == 0);
        s.offers.back().evaluation.arrival_seconds = 19.;
        CHECK(s.choose().selected == 1);
        const std::array reversed{s.offers[1], s.offers[0]};
        routing::Router router(s.graph, 1.);
        const auto choice = choose_assignment(s.graph, router, s.queue, s.turns, reversed, s.now);
        CHECK(choice.selected == 0);
    }
}
} // namespace
