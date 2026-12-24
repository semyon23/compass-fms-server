#include "missions/TrafficChanges.hpp"
#include "missions/TrafficWakeup.hpp"
#include "missions/PassHistory.hpp"
#include "missions/PassReservations.hpp"
#include "traffic/RoundSequence.hpp"
#include "missions/PassTrace.hpp"
#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>

namespace {
using namespace std::chrono_literals;
using traffic::TrafficChanges;
using Wake = traffic::TrafficWakeup;
using Cause = Wake::Cause;
using Json = nlohmann::json;
using Robot = TrafficChanges::Robot;
using fms::v1::RobotStatus;
using fms::v1::MoveProgress;

struct Pair {
    RobotStatus robot;
    MoveProgress move;
    std::string id = "trip", robot_id = "R";
    std::uint32_t attempt = 1;
    bool sending = false;

    Pair() {
        robot.set_robot_id("R");
        robot.set_mission_id(id);
        robot.mutable_observed_order()->set_order_id("trip-s1");
        robot.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
        robot.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
        robot.mutable_last_state_at()->set_seconds(100);
        robot.set_last_node_id("X");
        move.set_last_node_id("X");
        move.set_released_nodes(1);
        move.set_total_nodes(3);
        move.set_waiting_for_release(true);
    }

    bool paired(std::string_view stream = "D") const {
        return TrafficChanges::Step{"D",robot_id,id,1,attempt,move,sending}.matches(robot, stream, 100000);
    }

    void state(const Json& e) {
        robot.set_robot_id(e.at("robot"));
        robot.set_last_node_id(e.at("node"));
        robot.set_driving(e.at("driving"));
        robot.set_paused(e.at("paused"));
        robot.set_connection(static_cast<fms::v1::ConnectionState>(e.at("connection").get<int>()));
        auto& o = *robot.mutable_observed_order();
        o.set_order_id(e.at("order"));
        o.set_update_id(e.at("update"));
        o.set_node_sequence(e.at("sequence"));
    }

    void progress(const Json& e) {
        const auto& s = e.at("status");
        REQUIRE(s.at("mission") == id);
        REQUIRE(s.at("step") == "s1");
        const auto& p = s.at("moves").back();
        REQUIRE(p.at("step") == s.at("step"));
        attempt = p.at("attempt");
        move.set_last_node_id(p.at("node"));
        move.set_last_node_index(p.at("index"));
        move.set_released_nodes(p.at("released"));
        move.set_waiting_for_release(p.at("waiting"));
        move.set_base_requested(p.at("base_request"));
        move.set_revision(p.at("revision"));
        move.set_confirmed_revision(p.at("confirmed"));
    }
};
}

TEST_CASE("B23 step change at n061 only signals after both inputs", "[traffic-events][wake-b23]") {
    std::ifstream in(std::filesystem::path(__FILE__).parent_path() / "fixtures/traffic_wakeup_b23.json");
    REQUIRE(in.good());
    const auto data = Json::parse(in);
    const auto& e = data.at("records");
    REQUIRE(e.size() == 10);
    const auto at = [&](int i, const char* key = "steady_us") {
        return Wake::Time{std::chrono::microseconds(e[i].at(key).get<std::int64_t>())};
    };
    Pair p;
    p.id = data.at("id");
    p.robot_id = e[3].at("status").at("robot");
    p.robot.set_mission_id(p.id);
    p.move.set_total_nodes(data.at("total_nodes"));
    p.state(e[2]);
    p.progress(e[3]);
    REQUIRE(p.robot.last_node_id() == p.move.last_node_id());
    REQUIRE(p.robot.observed_order().order_id() == p.id + "-s0");
    REQUIRE_FALSE(p.paired());
    CHECK(at(6) - at(4) == 74899us);
    CHECK(at(9,"start_us") - at(6) == 126479us);

    Wake wake;
    REQUIRE(wake.arm(at(4)) > at(6));
    SECTION("recorded order") {
        const auto before = p.move;
        p.progress(e[5]);
        REQUIRE(TrafficChanges::progress(before,p.move));
        REQUIRE_FALSE(p.paired());
        const auto old = p.robot;
        p.state(e[6]);
        REQUIRE(TrafficChanges::robot(&old,p.robot,100000) == Robot::Move);
        REQUIRE(p.paired());
        REQUIRE(wake.notify(Cause::State,at(6)));
    }
    SECTION("robot first") {
        p.state(e[6]);
        REQUIRE_FALSE(p.paired());
        p.progress(e[5]);
        REQUIRE(p.paired());
        REQUIRE(wake.notify(Cause::Progress,at(6)));
    }
    const auto batch = wake.begin(at(6));
    CHECK(batch.early);
    CHECK(batch.count == 1);
    // Следующее требование продления само по себе важно. Позиция та же.
    const auto before = p.move;
    p.progress(e[7]);
    CHECK(TrafficChanges::progress(before,p.move));
    CHECK(p.paired());
    const auto old = p.robot;
    p.state(e[8]);
    CHECK(TrafficChanges::robot(&old,p.robot,100000) == Robot::Same);
    CHECK_FALSE(TrafficChanges::progress(p.move,p.move));
}

TEST_CASE("A different command cannot trigger a matched move", "[traffic-events]") {
    Pair p;
    REQUIRE(p.paired());
    SECTION("other stream") { CHECK_FALSE(p.paired("D2")); CHECK_FALSE(p.paired("")); return; }
    SECTION("other mission") { p.robot.set_mission_id("peer"); }
    SECTION("other robot") { p.robot.set_robot_id("peer"); }
    SECTION("no attempt") { p.attempt = 0; }
    SECTION("retry") {
        p.attempt = 2;
        REQUIRE_FALSE(p.paired());
        p.robot.mutable_observed_order()->set_order_id("trip-s1-a2");
        CHECK(p.paired());
        return;
    }
    SECTION("other step") { p.robot.mutable_observed_order()->set_order_id("trip-s2"); }
    SECTION("other node") { p.move.set_last_node_id("Y"); }
    SECTION("same node next occurrence") { p.robot.mutable_observed_order()->set_node_sequence(2); }
    SECTION("odd sequence") { p.robot.mutable_observed_order()->set_node_sequence(1); }
    SECTION("old state") { p.robot.mutable_last_state_at()->set_seconds(69); }
    SECTION("rejected") { p.move.set_update_rejected("bad"); }
    SECTION("pending revision") { p.move.set_revision(2); }
    SECTION("tail confirmed by dispatch before State") {
        p.move.set_revision(1);
        p.move.set_confirmed_revision(1);
        REQUIRE_FALSE(p.paired());
        p.sending = true;
        p.robot.mutable_observed_order()->set_update_id(1);
        REQUIRE_FALSE(p.paired());
        p.sending = false;
        REQUIRE(p.paired());
        return;
    }
    SECTION("disconnected") { p.robot.set_connection(fms::v1::CONNECTION_STATE_OFFLINE); }
    SECTION("pause") { p.robot.set_paused(true); }
    SECTION("order ended") { p.robot.mutable_observed_order()->set_idle(true); }
    SECTION("out of base") { p.move.set_released_nodes(0); }
    SECTION("new step still moving") { p.robot.set_driving(true); }
    CHECK_FALSE(p.paired());
}

TEST_CASE("State changes include safety and freshness, not just timestamps", "[traffic-events]") {
    Pair p;
    const auto before = p.robot;
    auto change = [&]{ return TrafficChanges::robot(&before,p.robot,100000); };
    SECTION("same timestamp with real change") { p.robot.set_driving(true); CHECK(change()==Robot::Move); }
    SECTION("repeat") {
        auto recent = before;
        recent.mutable_last_state_at()->set_nanos(10);
        CHECK(TrafficChanges::robot(&before,recent,100001)==Robot::Same);
        recent.mutable_power()->set_state_of_charge(90);
        CHECK(TrafficChanges::robot(&before,recent,100001)==Robot::Same);
    }
    SECTION("fresh again") {
        p.robot.mutable_last_state_at()->set_seconds(60);
        CHECK(TrafficChanges::robot(&p.robot,before,100000)==Robot::Move);
        CHECK(TrafficChanges::robot(&before,p.robot,100000)==Robot::Context);
    }
    SECTION("disconnected") { p.robot.set_connection(fms::v1::CONNECTION_STATE_OFFLINE); CHECK(change()==Robot::Context); }
    SECTION("paused") { p.robot.set_paused(true); CHECK(change()==Robot::Context); }
    SECTION("safety field") { p.robot.mutable_safety()->set_field_violation(true); CHECK(change()==Robot::Context); }
    SECTION("error") { p.robot.add_errors()->set_level(fms::v1::ERROR_LEVEL_FATAL); CHECK(change()==Robot::Context); }
    SECTION("free robot") { p.robot.clear_mission_id(); CHECK(change()==Robot::Context); }
}

TEST_CASE("One timer collects a burst and preserves signals during a round", "[traffic-events]") {
    boost::asio::io_context io;
    boost::asio::steady_timer timer(io);
    Wake wake;
    const auto now = std::chrono::steady_clock::now();
    timer.expires_at(wake.arm(now));
    unsigned runs = 0;
    timer.async_wait([&](auto error) {
        CHECK(error == boost::asio::error::operation_aborted);
        ++runs;
        const auto first = wake.begin(now+5ms);
        CHECK(first.first == Cause::Progress);
        CHECK(first.count == 128);
        CHECK(first.early);
        CHECK_FALSE(wake.notify(Cause::Command,now+6ms));
    });
    for (unsigned i=0;i<128;++i)
        if (wake.notify(i ? Cause::State : Cause::Progress,now+1ms)) REQUIRE(timer.cancel()==1);
    io.run();
    REQUIRE(runs == 1);
    CHECK(wake.arm(now+7ms) == now+7ms);
    const auto next = wake.begin(now+7ms);
    CHECK(next.first == Cause::Command);
    CHECK(next.count == 1);
    CHECK(wake.arm(now+8ms) == now+200ms);
    CHECK_FALSE(wake.begin(now+200ms).early);
    CHECK(wake.arm(now+202ms) == now+402ms);
}

TEST_CASE("Repeated inputs cannot postpone an earlier exit review", "[traffic-events]") {
    Wake wake;
    Wake::Time t{10s};
    wake.watch("A",t+45ms);
    for(int i=0;i<4;i++) {
        const auto now=t+i*10ms;
        CHECK(wake.arm(now)==t+45ms);
        CHECK(wake.notify(Cause::State,now+5ms));
        CHECK(wake.begin(now+6ms).early);
        wake.watch("A",t+500ms);
    }
    CHECK(wake.arm(t+41ms)==t+45ms);
    CHECK_FALSE(wake.begin(t+45ms).early);
    CHECK(wake.arm(t+49ms)==t+200ms);
    // Отмена могла проиграть готовому таймеру. Пакет остаётся в этом проходе.
    CHECK(wake.notify(Cause::State,t+200ms));
    const auto due = wake.begin(t+201ms);
    CHECK_FALSE(due.early);
    CHECK(due.count == 1);
}

TEST_CASE("Early rounds preserve one-shot reviews for unrelated missions", "[traffic-events]") {
    traffic::PassHistory history;
    const traffic::JointBoundary boundary{"wait/1/0", 7, 3};
    auto active = [](const auto&){ return true; };
    bool sending = true;
    auto pending = [&](const auto& peer){ return sending && peer=="lead"; };
    REQUIRE(history.defer_once("wait",boundary));
    history.expect_approach("wait",{boundary,1,"lead","lead/1/0",7,{}});
    for(int i=0;i<3;i++) {
        CHECK(history.begin(active,true,pending).empty());
        CHECK(history.defer_once("wait",boundary));
    }
    sending=false;
    CHECK(history.begin(active,true,pending).contains("wait"));
    CHECK(history.begin(active,true,pending).empty());
    CHECK(history.begin(active).empty());
    CHECK_FALSE(history.defer_once("wait",boundary));
}

TEST_CASE("Capacity continuation yields between batches and cannot repeat without work", "[traffic-events]") {
    Wake wake;
    Wake::Time now{10s};
    REQUIRE(wake.arm(now)==now+200ms);
    REQUIRE(wake.notify(Cause::Progress,now));
    using traffic::PassReservations;
    using traffic::TrafficSnapshot;
    struct Round {
        PassReservations& changes;
        std::size_t offset;
        bool full() const { return changes.full(); }
        void resume() {}
        void link() {}
        void rank() {}
        void resolve() {}
        void plan(std::size_t i) {
            auto base = changes.base(std::to_string(offset+i));
            base.nodes.push_back(7);
            base.edges.push_back(8);
            changes.record(std::move(base),2);
        }
    };
    TrafficSnapshot::Bases fleet;
    for(std::size_t i=0;i<2*PassReservations::limit+5;++i){
        auto id=std::to_string(i);
        fleet.emplace(id,traffic::ProtectedRoute{id,id+"/0/s0","map",2,{2,4},{6},1});
    }
    std::size_t offset=0;
    for (int pass=0;pass<3;++pass) {
        REQUIRE(wake.begin(now).count==1);
        TrafficSnapshot snapshot{0,{},fleet,[](const auto&){ return nullptr; }};
        PassReservations changes(snapshot);
        Round round{changes,offset};
        const auto result=traffic::run_round(round,fleet.size()-offset);
        offset+=changes.count();
        REQUIRE((result==traffic::RoundResult::Full)==(pass<2));
        if (changes.full()) CHECK_FALSE(wake.notify(Cause::Capacity,now));
        CHECK(wake.arm(now)==(pass<2 ? now : now+200ms));
    }
    CHECK(offset==fleet.size());
    CHECK(wake.begin(now+200ms).count==0);
}

TEST_CASE("The trace distinguishes a progress wake from a timeout", "[traffic-events]") {
    using traffic::replay::PassTrace;
    PassTrace trace;
    Json last;
    trace.configure("M",[](const auto&){},[&](const auto& row){last=Json::parse(row);});
    Wake::Time t{10s};
    Wake wake;
    trace.arm(t,wake.arm(t));
    REQUIRE(wake.notify(Cause::Progress,t+1ms));
    CHECK_FALSE(wake.notify(Cause::State,t+2ms));
    trace.begin(t+3ms,wake.begin(t+3ms));
    trace.finish("complete",1,t+4ms);
    CHECK(last["trigger"]=="progress");
    CHECK(last["changes"]==2);
    CHECK(last["first_change_us"]==10001000);
    CHECK(last["early"]==true);
    trace.arm(t+5ms,wake.arm(t+5ms));
    trace.begin(t+200ms,wake.begin(t+200ms));
    trace.finish("complete",0,t+201ms);
    CHECK(last["trigger"]=="timer");
    CHECK(last["changes"]==0);
    CHECK_FALSE(last.contains("first_change_us"));
}
