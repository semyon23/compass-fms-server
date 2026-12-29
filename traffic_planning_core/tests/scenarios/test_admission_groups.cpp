#include "../support/AdmissionFixture.hpp"
#include "../support/DeadlockFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A pocket releases only the yielding robot and only on a fresh snapshot", "[admission]") {
    auto fleet = exchange(with_pocket());
    const auto result = select_base(fleet);
    REQUIRE(result.plans.size() == 2);
    const auto& yield = result.plans.front();
    CHECK(yield.cycle == CycleAction::Yield);
    CHECK(yield.decision == Decision::Reroute);
    CHECK(yield.edges == std::vector<std::string>{"ap"});
    CHECK(yield.base_end == 1);
    CHECK(yield.required.size() == 2);
    CHECK(result.plans.back().required.empty());
    CHECK(result.plans.back().base_end == 0);
    CHECK(result.reservations.robots.at("R1").route->edges.empty());
    CHECK(fleet.execution().edges.front() == "ab");
}

TEST_CASE("A limit shorter than the escape cannot strand a robot on the way to a pocket", "[admission]") {
    auto map = exchange_map();
    map.nodes.push_back({"T", {0, 0.6}});
    map.nodes.push_back({"P", {0, 4}});
    map.edges.push_back({"at", "A", "T"});
    map.edges.push_back({"tp", "T", "P"});
    map.edges.push_back({"pt", "P", "T"});
    map.edges.push_back({"ta", "T", "A"});
    auto fleet = exchange(map);
    const auto result = select_base(fleet, {1});
    REQUIRE(result.waiting.cycles.front().edges.size() == 2);
    CHECK(result.plans.front().required.empty());
    CHECK(result.plans.front().base_end == 0);
    CHECK(choice(fleet).base_end == 2);
}

TEST_CASE("A closed swap never receives a partial exchange", "[admission]") {
    auto fleet = exchange();
    const auto result = select_base(fleet);
    for (const auto& plan : result.plans) {
        CHECK(plan.cycle == CycleAction::NeedsControl);
        CHECK(plan.base_end == 0);
        CHECK(plan.required.empty());
        CHECK(plan.decision == Decision::Blocked);
    }
}

TEST_CASE("Protection of a prior command wins even when the response is absent", "[admission]") {
    auto fleet = pbs_crossing();
    fleet.snapshot.executions.back().pending_extension = PendingExtension{"sent", 1};
    const auto result = select_base(fleet);
    CHECK(result.plans.back().reason == FlowReason::PendingCommand);
    CHECK(result.plans.back().decision == Decision::Wait);
    CHECK(result.plans.front().required.empty());
    CHECK(result.plans.back().required.empty());
    CHECK(result.reservations.robots.at("R2").route->pending->command_id == "sent");
}

TEST_CASE("A planned turnback must not lose its only exit to another new stop", "[admission]") {
    SippFixture fleet({.nodes = {{"A", {0, -6}}, {"B", {0, 0}}, {"T", {0, 5}}, {"C", {5, 0}}},
                       .edges = {{"ab", "A", "B"}, {"bt", "B", "T"}, {"tb", "T", "B"}, {"cb", "C", "B"}}});
    fleet.set_path("R1", "B", {"bt", "tb"}, 0);
    fleet.set_path("R2", "C", {"cb"}, 0);
    fleet.execution().operations.push_back({"load", 1});
    const auto result = select_base(fleet);
    const auto& approach = result.plans.front();
    CHECK(approach.base_end == 1);
    REQUIRE(approach.return_exit);
    CHECK(approach.return_exit->area.overlaps(location(0).area));
    CHECK(result.plans.back().required.empty());
    CHECK(result.waiting.returns.empty());
    CHECK(fleet.state.returns.empty());
}

TEST_CASE("A parked robot clear of the entry can still prevent a U-turn at the tip", "[admission]") {
    SippFixture fleet({.nodes = {{"J", {0, 0}}, {"T", {0, 5}}, {"H", {0.82, 5}}},
                       .edges = {{"jt", "J", "T"}, {"tj", "T", "J"}}});
    fleet.set_path("R1", "J", {"jt", "tj"}, 0);
    fleet.execution().operations.push_back({"pickup", 1});
    fleet.add_idle("R2", "H", {0.82, 5});
    const auto result = select_base(fleet);
    CHECK(result.flow.limits.at("R1").through == 1);
    const auto& plan = result.plans.front();
    CHECK(plan.base_end == 0);
    CHECK(plan.required.empty());
    CHECK(plan.reason == FlowReason::RequiredExit);
    CHECK(plan.blocker == "R2");
}

TEST_CASE("A PBS goal at the tip must not drop the recorded reversal after arrival", "[admission]") {
    SippFixture fleet({.nodes = {{"J", {0, 0}}, {"T", {0, 5}}},
                       .edges = {{"jt", "J", "T"}, {"tj", "T", "J"}}});
    fleet.set_path("R1", "J", {"jt", "tj"}, 0);
    request_move(fleet, "R1", "T");
    const auto plan = choice(fleet);
    CHECK(plan.base_end == 1);
    CHECK(plan.edges == fleet.execution().edges);
    CHECK(plan.return_exit.has_value());
}

TEST_CASE("A new destination after a consumed horizon extends the existing execution", "[admission]") {
    SippFixture fleet;
    fleet.set_path("R1", "A", {"ab"}, 1);
    request_move(fleet, "R1", "D");
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::Extend);
    CHECK(plan.previous_end == 1);
    CHECK(plan.base_end == 3);
    CHECK(plan.edges == std::vector<std::string>{"ab", "bc", "cd"});
}

TEST_CASE("A late response cannot cause new reservations on an old issued path", "[admission]") {
    SippFixture fleet;
    fleet.execution().base_end = 1;
    fleet.execution().pending_extension = PendingExtension{"outgoing", 2};
    fleet.accept();
    fleet.execution().pending_extension.reset();
    request_move(fleet, "R1", "D");
    const auto result = select_base(fleet);
    const auto& plan = result.plans.front();
    CHECK(plan.base_end == 1);
    CHECK(plan.reason == FlowReason::PendingCommand);
    CHECK(plan.required.empty());
    CHECK(result.reservations.robots.at("R1").route->pending->command_id == "outgoing");
}

TEST_CASE("Separate idle starts get disjoint rights with no synthetic execution in the snapshot", "[admission]") {
    auto fleet = pbs_crossing();
    const auto braking = fleet.execution().braking;
    fleet.snapshot.executions.clear();
    for (auto& robot : fleet.snapshot.robots) {
        robot.stationary = StationaryObservation{1, 0ms, 1s, fleet.environment.network().nodes.at(robot.node_id).point.position};
    }
    for (auto& job : fleet.snapshot.movements) {
        job.timing->idle_surroundings.emplace();
        job.timing->idle_braking = braking;
    }
    const auto result = select_base(fleet);
    CHECK(result.plans.front().decision == Decision::Start);
    CHECK(result.plans.back().decision == Decision::Wait);
    CHECK(result.plans.back().required.empty());
    CHECK(result.motion.empty());
    for (const auto& plan : result.plans) {
        CHECK_FALSE(plan.execution);
        CHECK_FALSE(result.reservations.robots.at(plan.robot_id).route);
    }
}

TEST_CASE("A changed target cannot steal a promised future station visit", "[admission]") {
    auto map = detour();
    map.stations.push_back({"dock", StationKind::Loading, {3, 1}, {"B"}});
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.execution().station_visits[1] = "dock";
    request_move(fleet, "R1", "C");
    const auto plan = choice(fleet);
    CHECK(plan.reason == FlowReason::PlanChanged);
    CHECK(plan.required.empty());
    CHECK(plan.edges == fleet.execution().edges);
}

TEST_CASE("A robot assigned to a station reserves the station as well as its approach", "[admission]") {
    auto map = timed_path();
    map.stations.push_back({"dock", StationKind::Loading, {12, 3}, {"D"}});
    SippFixture fleet(map);
    start_from_rest(fleet, "dock");
    const auto plan = choice(fleet);
    REQUIRE(plan.base_end == 3);
    CHECK(uses(plan.required.back(), NodeUse{"D"}));
    CHECK(uses(plan.required.back(), StationUse{"dock"}));
}

TEST_CASE("A blocked distant goal still permits a safe prefix on the existing route", "[admission]") {
    SippFixture fleet;
    fleet.add_idle("R2", "D", {12, 0});
    request_move(fleet, "R1", "D");
    const auto result = select_base(fleet);
    REQUIRE(result.plans.size() == 1);
    const auto& plan = result.plans.front();
    CHECK(plan.base_end == 2);
    CHECK(plan.decision == Decision::Extend);
    CHECK(plan.blocker == "R2");
    CHECK(plan.required.size() == 4);
    CHECK(result.waiting.clearances.size() == 1);
}

TEST_CASE("A failed search for a different destination cannot release the old route", "[admission]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ab", "bd"}, 0);
    fleet.add_idle("R2", "C", {0, 2});
    request_move(fleet, "R1", "C");
    const auto plan = choice(fleet);
    CHECK(plan.base_end == 0);
    CHECK(plan.required.empty());
    CHECK(plan.decision == Decision::Blocked);
    CHECK(plan.blocker == "R2");
}

TEST_CASE("No search budget and no physical route give different control decisions", "[admission]") {
    SippFixture fleet;
    request_move(fleet, "R1", "D");
    const auto capped = select_base(fleet, {}, 0);
    CHECK(capped.plans.at(0).decision == Decision::SearchLimitReached);
    CHECK(capped.plans.at(0).required.empty());
    fleet.set_path("R1", "D", {}, 0);
    fleet.snapshot.movements.front().goal_id = "A";
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::NoRoute);
    CHECK(plan.required.empty());
}

TEST_CASE("Earlier arrival at a future crossing beats input order without an explicit PBS edge", "[admission]") {
    SippFixture fleet({.nodes = {{"A", {-20, 0}}, {"W", {-3, 0}}, {"E", {3, 0}}, {"S", {0, -3}}, {"N", {0, 3}}},
                       .edges = {{"aw", "A", "W"}, {"we", "W", "E"}, {"sn", "S", "N"}}});
    fleet.set_path("R1", "A", {"aw", "we"}, 0);
    fleet.set_path("R2", "S", {"sn"}, 0);
    request_move(fleet, "R1", "E");
    request_move(fleet, "R2", "N");
    const auto result = select_base(fleet);
    const auto& approach = result.plans.at(0);
    CHECK(approach.base_end == 1);
    CHECK(approach.blocker == "R2");
    CHECK(approach.reason == FlowReason::PassageOrder);
    CHECK(result.plans.at(1).base_end == 1);
    CHECK(result.proposals.at(0).order.empty());
}

TEST_CASE("Estimated release of an already committed crossing cannot replace a State", "[admission]") {
    auto fleet = pbs_crossing();
    fleet.snapshot.executions[1].base_end = 1;
    const auto plan = choice(fleet);
    CHECK(plan.base_end == 0);
    CHECK(plan.required.empty());
    CHECK(plan.decision == Decision::Wait);
    fleet.snapshot.now = 12s;
    for (auto& execution : fleet.snapshot.executions) {
        ++execution.observation->sequence;
        execution.observation->observed_at = 12s;
    }
    CHECK(choice(fleet).required.empty());
}

TEST_CASE("An amended route retains the already granted part in motion", "[admission]") {
    SippFixture fleet({.nodes = {{"A", {-4, 0}}, {"B", {0, 0}}, {"C", {3, 0}}, {"D", {6, 0}}, {"P", {3, 5}}},
                       .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"cd", "C", "D"},
                                 {"bp", "B", "P"}, {"pd", "P", "D"}}});
    fleet.set_path("R1", "A", {"ab", "bc", "cd"}, 1);
    fleet.on_edge(0, {-3, 0});
    fleet.context().first_blocked_edge = 1;
    request_move(fleet, "R1", "D");
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::Reroute);
    CHECK(plan.previous_end == 1);
    CHECK(plan.base_end == 3);
    CHECK(plan.edges == std::vector<std::string>{"ab", "bp", "pd"});
    REQUIRE_FALSE(plan.required.empty());
    CHECK(plan.required.front().visit == 2);
}

TEST_CASE("Proposed space cannot become actual rights through generic acceptance", "[admission]") {
    MotionFixture fleet;
    const auto result = select_base(fleet);
    CHECK(fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Discarded}).value() ==
          fleet.state);
    CHECK(fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Applied}) ==
          std::unexpected(PlanningError::RoutingUnavailable));
}

TEST_CASE("A blocked independent request does not stop another component", "[admission]") {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {5, 0}}, {"C", {0, 20}}, {"D", {5, 20}}},
                       .edges = {{"ab", "A", "B"}, {"cd", "C", "D"}}});
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.set_path("R2", "C", {"cd"}, 0);
    fleet.add_idle("R3", "D", {5, 20});
    request_move(fleet, "R1", "B");
    request_move(fleet, "R2", "D");
    const auto result = select_base(fleet);
    REQUIRE(result.plans.size() == 2);
    CHECK(result.plans.front().base_end == 1);
    CHECK(result.plans.back().required.empty());
    CHECK(result.plans.back().blocker == "R3");
}

} // namespace
} // namespace traffic_planning_core::test
