#include "missions/ExtensionCommand.hpp"
#include "missions/MoveObservation.hpp"
#include <catch2/catch_test_macros.hpp>

namespace {
using namespace traffic;
namespace fms1 = fms::v1;

struct Move {
    Graph graph{.map_id="map", .version=1};
    ProtectedRoute base{"R","trip/0/s0","map",1,{0,1},{0},0};
    fms1::RobotStatus state;
    fms1::MoveProgress progress;
    std::string mission = "trip";
    Move() {
        graph.nodes = {{"A",0,0},{"B",2,0},{"C",4,0}};
        graph.node_index = {{"A",0},{"B",1},{"C",2}};
        graph.edges = {{"AB",0,1,2},{"BC",1,2,2}};
        graph.edge_index = {{"AB",0},{"BC",1}};
        state.set_robot_id("R");
        state.set_mission_id(mission);
        state.set_connection(fms1::CONNECTION_STATE_ONLINE);
        state.set_operating_mode(fms1::OPERATING_MODE_AUTOMATIC);
        state.mutable_safety()->set_emergency_stop(fms1::EMERGENCY_STOP_NONE);
        state.set_last_node_id("A");
        state.set_localized(true);
        state.mutable_pose()->set_map_id("map");
        state.set_driving(true);
        auto* order = state.mutable_observed_order();
        order->set_order_id("trip-s0");
        order->set_node_sequence(0);
        order->set_update_id(1);
        progress.set_last_node_id("A");
        progress.set_last_node_index(0);
        progress.set_released_nodes(2);
        progress.set_total_nodes(3);
        progress.set_revision(1);
        progress.set_confirmed_revision(1);
    }
    MoveObservation read(Time age = 0) const {
        return {graph,base,state,progress,mission,0,100,age};
    }
};

TEST_CASE("A pending grant belongs to one confirmed move and reservation snapshot", "[move-observation]") {
    Move m;
    const auto checked = m.read().revision(12,0);
    REQUIRE(checked);
    CHECK(m.read().revision(12,0) == checked);
    CHECK(m.read().revision(12,1) != checked); // Выдали соседу в том же такте.
    CHECK(m.read().revision(13,0) != checked);
    CHECK_FALSE(m.read(-1).revision(12,0));
    CHECK_FALSE(m.read(DetourTiming::state_interval+1).revision(12,0));
    SECTION("Retry of the same step") { m.base.key = "trip/1/s0"; }
    SECTION("Next step") { m.state.mutable_observed_order()->set_order_id("trip-s1"); }
    SECTION("State before confirmation") { m.progress.set_revision(2); }
    SECTION("Different update") { m.state.mutable_observed_order()->set_update_id(2); }
    SECTION("Unknown pose") { m.state.set_localized(false); }
    SECTION("New graph") { ++m.graph.version; }
    SECTION("Pause") { m.state.set_paused(true); }
    SECTION("Lost connection") { m.state.set_connection(fms1::CONNECTION_STATE_OFFLINE); }
    SECTION("Same node on the return") { m.state.mutable_observed_order()->set_node_sequence(4); }
    SECTION("Progress before the State") { m.progress.set_last_node_index(1); }
    SECTION("Unconfirmed size") { m.progress.set_released_nodes(3); }
    SECTION("Robot rejected the update") { m.progress.set_update_rejected("rejected"); }
    SECTION("Revision overflow") {
        m.progress.set_revision(UINT32_MAX);
        m.progress.set_confirmed_revision(UINT32_MAX);
        m.state.mutable_observed_order()->set_update_id(UINT32_MAX);
    }
    CHECK(m.read().revision(12,0) != checked);
}

TEST_CASE("Only aligned streams confirm a stop for a new tail", "[move-observation]") {
    Move m;
    const TimedDetourPlanner planner(m.graph,1.);
    const auto old = m.read().revision(12,0);
    REQUIRE(old);
    m.progress.set_base_requested(true);
    const auto renewal = m.read().renewal(planner);
    REQUIRE(renewal);
    CHECK_FALSE(renewal->uncontested);
    CHECK(renewal->remaining == 2000);
    m.state.set_driving(false);
    m.state.mutable_pose()->set_x(2);
    CHECK_FALSE(m.read().revision(12,0)); // Одна поза не разрешает сменить путь.
    m.state.set_last_node_id("B");
    m.state.mutable_observed_order()->set_node_sequence(2);
    CHECK(m.read().motion(planner.forecast,100).arrival);
    CHECK_FALSE(m.read().revision(12,0)); // State опередил журнал.
    m.base.reached = 1;
    m.progress.set_last_node_index(1);
    m.progress.set_last_node_id("B");
    CHECK_FALSE(m.read().revision(12,0));
    m.progress.set_waiting_for_release(true);
    const auto stop = m.read().revision(12,0);
    REQUIRE(stop);
    CHECK(stop != old);
    CHECK_FALSE(m.read().renewal(planner));
    CHECK(m.read().motion(planner.forecast,100).boundary_state_ms == 100);
    // Возраст прогноза соседа и срок подтверждённой остановки — разные условия.
    // Стоящий робот не обязан повторять запрос на каждом такте control.
    m.progress.set_base_requested(false);
    CHECK(m.read(29'999).revision(12,0) == stop);
    CHECK(m.read(30'000).revision(12,0) == stop);
    CHECK_FALSE(m.read(30'001).revision(12,0));
    CHECK_FALSE(m.read(29'999).motion(planner.forecast,100).fresh);
    m.state.set_driving(true);
    CHECK_FALSE(m.read().revision(12,0));
}

TEST_CASE("Ordinary State allows early review only on a confirmed moving base", "[move-observation][rolling-renewal]") {
    Move m;
    const TimedDetourPlanner planner(m.graph, 1.);
    // В B24 прошло больше двух секунд после State. Прогноз уже устарел.
    const auto review = [&]{ return m.read(3'300).renewal(planner); };
    REQUIRE(review());
    CHECK(review()->uncontested);
    SECTION("Pause") { m.state.set_paused(true); }
    SECTION("Stopped") { m.state.set_driving(false); }
    SECTION("No communication") { m.state.set_connection(fms1::CONNECTION_STATE_OFFLINE); }
    SECTION("No confirmation") { m.progress.set_revision(2); }
    SECTION("Rejected") { m.progress.set_update_rejected("blocked"); }
    SECTION("Different map") { ++m.graph.version; }
    SECTION("Unknown order") { m.state.mutable_observed_order()->set_order_id("different-s0"); }
    SECTION("Expired State") { CHECK_FALSE(m.read(30'001).renewal(planner)); return; }
    SECTION("Explicit request keeps the normal path") {
        m.progress.set_base_requested(true);
        REQUIRE(review());
        CHECK_FALSE(review()->uncontested);
        return;
    }
    CHECK_FALSE(review());
}

TEST_CASE("The outgoing command takes the next revision of the confirmed step", "[move-observation]") {
    Move m;
    const auto request = ExtensionCommand::prepare(m.mission,0,m.progress,3);
    CHECK(request.mission_id() == "trip");
    CHECK(request.move_node_id() == "s0");
    CHECK(request.released_nodes() == 3);
    CHECK(request.revision() == 2);
    CHECK_FALSE(request.has_replace_tail());
    CHECK_NOTHROW(ExtensionCommand(request,m.progress));
    m.progress.set_confirmed_revision(0);
    CHECK_THROWS_AS(ExtensionCommand(request,m.progress),std::invalid_argument);
    m.progress.set_revision(UINT32_MAX);
    CHECK_THROWS_AS(ExtensionCommand::prepare(m.mission,0,m.progress,3),std::invalid_argument);
}
} // namespace
