#include "Warehouse.hpp"
#include "../support/CycleFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <set>

namespace traffic_planning_core::replay {
namespace {

using namespace std::chrono_literals;

const Frame& frame(std::string_view name) {
    const auto found = std::ranges::find(frames(), name, &Frame::name);
    REQUIRE(found != frames().end());
    return *found;
}

const RobotPlan& decision(const PlanningResult& result, std::string_view id) {
    const auto found = std::ranges::find(result.plans, id, &RobotPlan::robot_id);
    REQUIRE(found != result.plans.end());
    return *found;
}

TEST_CASE("Warehouse v10 uses the same map and six current participants in each independent cut", "[replay]") {
    const auto env = prepare_warehouse();
    CHECK(env.network().nodes.size() == 65);
    CHECK(env.network().edges.size() == 144);
    REQUIRE(frames().size() == 7);
    for (const auto& cut : frames()) {
        CAPTURE(cut.name);
        REQUIRE(cut.robots.size() == 6);
        std::set<std::string> seen;
        for (const auto& robot : cut.robots) {
            REQUIRE(seen.insert(robot.robot).second);
            REQUIRE(robot.reached <= robot.confirmed);
            REQUIRE(robot.confirmed <= robot.held);
            REQUIRE(robot.held < robot.nodes.size());
            CHECK(robot.age_ms >= 0);
            CHECK(Milliseconds{robot.age_ms} <= cut.time);
            if (!robot.request_line) CHECK(robot.nodes.size() == robot.held + 1);
        }
    }
}

TEST_CASE("The next historical order cannot leak into the source frame", "[replay]") {
    const auto before = restore(frame("A-194"), 15s);
    const auto after = restore(frame("A-195"), 15s);
    const auto& follower = before.executions.at(2);
    REQUIRE(follower.id.robot_id == "amr-03");
    CHECK(follower.base_end == 3);
    CHECK(follower.edges.at(4) == "n005_n054");
    CHECK(after.executions.at(2).base_end == 5);
    CHECK(after.executions.at(2).edges.at(4) == "n005_n004");
    CHECK(before.executions.at(4).base_end == 3);
    CHECK(after.executions.at(4).base_end == 3);
    CHECK(before.movements.size() == 2);
    CHECK(after.movements.size() == 1);
}

TEST_CASE("Every recorded prefix survives and all proposed rights are compatible", "[replay]") {
    const auto env = prepare_warehouse();
    for (const auto& cut : frames()) {
        CAPTURE(cut.name);
        const auto snapshot = restore(cut, 15s);
        const auto result = calculate(env, snapshot).value();
        std::vector<SpaceRequest> rights;
        REQUIRE(result.plans.size() == snapshot.executions.size());
        for (const auto& path : snapshot.executions) {
            const auto& plan = decision(result, path.id.robot_id);
            const auto protected_end = path.pending_extension ? path.pending_extension->end_visit : path.base_end;
            REQUIRE(plan.edges.size() >= protected_end);
            CHECK(std::equal(path.edges.begin(), path.edges.begin() + protected_end, plan.edges.begin()));
            CHECK(plan.previous_end == path.base_end);
            CHECK(plan.base_end >= path.base_end);
            CHECK(plan.required.size() == 2 * (plan.base_end - plan.previous_end));
            if (path.pending_extension) CHECK(plan.required.empty());
            for (const auto& item : plan.required) rights.push_back({plan.robot_id, item});
        }
        CHECK_FALSE(result.reservations.check_batch(rights));
        CHECK(TrafficPlanner{}.apply_feedback({}, result, test::responses(result, CommandOutcome::Unknown)));
    }
}

TEST_CASE("A stale robot is not erased to allow a fresh robot to enter the corridor", "[replay]") {
    const auto env = prepare_warehouse();
    for (const auto& cut : frames()) {
        CAPTURE(cut.name);
        const auto result = calculate(env, restore(cut, 500ms)).value();
        CHECK(std::ranges::any_of(result.reservations.robots, [](const auto& robot) {
            return robot.second.unbounded;
        }));
        for (const auto& plan : result.plans) CHECK(plan.required.empty());
    }
}

TEST_CASE("A 502 rejects the recorded observation just past its configured age limit", "[replay][gap]") {
    const auto env = prepare_warehouse();
    const auto& cut = frame("A-502");
    // This historical State is 12,002 ms old. These limits test the boundary, not a deployment setting.
    const auto expired = calculate(env, restore(cut, 12001ms)).value();
    const auto& held = decision(expired, "amr-06");
    CHECK(held.decision == Decision::InsufficientData);
    CHECK(held.required.empty());
    CHECK(held.base_end == held.previous_end);
    const auto accepted = calculate(env, restore(cut, 12002ms)).value();
    const auto& granted = decision(accepted, "amr-06");
    CHECK(granted.decision == Decision::Extend);
    CHECK(granted.base_end > granted.previous_end);
}

TEST_CASE("A 503 does not borrow a later MQTT observation to fill an inconsistent position", "[replay]") {
    const auto snapshot = restore(frame("A-503"), 15s);
    REQUIRE_FALSE(snapshot.executions.at(0).observation);
    const auto result = calculate(prepare_warehouse(), snapshot).value();
    CHECK(result.unreconciled.contains("amr-01"));
    for (const auto& plan : result.plans) CHECK(plan.required.empty());
    const auto& route = result.reservations.robots.at("amr-05").route;
    REQUIRE(route);
    REQUIRE(route->pending);
    CHECK(route->pending->end_visit == 9);
}

TEST_CASE("A 504 preserves the outstanding part of mission seven even before its next State", "[replay]") {
    const auto result = calculate(prepare_warehouse(), restore(frame("A-504"), 15s)).value();
    const auto& robot = result.reservations.robots.at("amr-06");
    REQUIRE(robot.route);
    CHECK(robot.route->base_end == 5);
    REQUIRE(robot.route->pending);
    CHECK(robot.route->pending->end_visit == 7);
    CHECK(robot.route->edges.at(6) == "n006_n043");
    CHECK(decision(result, "amr-06").required.empty());
}

TEST_CASE("A 194 keeps the issued detour and continues from n077 without R11", "[warehouse][turn]") {
    const auto env = prepare_warehouse();
    const auto position = env.network().nodes.at("n077").point.position;
    Frame cut{"R6", 1, 10s, {{"R6", 6, 0, 1, 1, 1, 0, position, 0., 0., false, false,
                             3, 3, 3, {"n055", "n005", "n029", "n077"}}}};
    auto snapshot = restore(cut, 500ms);
    snapshot.movements.front().goal_id = "n068";
    const auto result = calculate(env, snapshot).value();
    const auto& route = result.proposals.at(0).routes.at("R6").route;
    CHECK(route.edges.front() == "n077_n030");
    CHECK(route.nodes.back() == "n068");
    const auto& plan = decision(result, "R6");
    CHECK(plan.previous_end == 3);
    REQUIRE(plan.base_end > 3);
    CHECK(std::vector<std::string>(plan.edges.begin(), plan.edges.begin() + 4) ==
          std::vector<std::string>{"n055_n005", "n005_n029", "n029_n077", "n077_n030"});
}

PlanningSnapshot simultaneous_start(const PlanningEnvironment& env) {
    PlanningSnapshot snapshot{{env.id, 1}, 0ms, {}};
    const RoutingWindow timing{180s, StopContext{}};
    const auto add = [&](const std::string& id, const std::string& node, const std::string& goal) {
        GeometryState geometry{"recorded-radius", 0., std::vector<LoadFootprint>{}};
        StationaryObservation pose{1, 0ms, 500ms, env.network().nodes.at(node).point.position};
        snapshot.robots.push_back({id, node, 1., {}, {}, geometry, pose});
        snapshot.movements.push_back({"move-" + id, id, goal, timing});
    };
    add("R6", "n055", "n068");
    add("R11", "n054", "n067");
    return snapshot;
}

TEST_CASE("A 194 keeps the short route but holds the follower before n005", "[warehouse][joint]") {
    const auto env = prepare_warehouse();
    auto snapshot = simultaneous_start(env);
    SECTION("same snapshot in reverse order") {
        std::ranges::reverse(snapshot.movements);
        std::ranges::reverse(snapshot.robots);
    }
    SECTION("original order") {}
    const auto result = calculate(env, snapshot).value();
    const auto& follower = decision(result, "R6");
    const auto& leader = decision(result, "R11");
    CHECK(follower.required.empty());
    CHECK(follower.base_end == 0);
    CHECK(leader.base_end == 3);
    CHECK(follower.decision == Decision::Wait);
    CHECK(leader.decision == Decision::Start);
    REQUIRE(result.proposals.size() == 1);
    const auto& group = result.proposals.front();
    CHECK(group.routes.at("R6").route.edges == std::vector<std::string>{
        "n055_n005", "n005_n054", "n054_n021", "n021_n031", "n031_n068"});
    CHECK(group.cost.total_loss < 1s);
    CHECK_FALSE(group.limited);
    CHECK(group.routes.at("R6").route.nodes.back() == "n068");
    CHECK(group.routes.at("R11").route.nodes.back() == "n067");
    REQUIRE(result.reservations.robots.at("R11").occupancy);
    CHECK(result.reservations.robots.at("R11").occupancy->stationary.has_value());
    CHECK(result.reservations.blocker("R6", group.routes.at("R6").route.schedule->reservations.at(3).space));
}

TEST_CASE("Optional A 194 comparisons describe the bypass without changing any issued right", "[warehouse][joint]") {
    const auto env = prepare_warehouse();
    const auto snapshot = simultaneous_start(env);
    const auto baseline = calculate(env, snapshot).value();
    REQUIRE(baseline.proposals.at(0).alternatives.empty());
    GroupSearchOptions options{default_branches};
    options.record_alternatives = true;
    const auto result = TrafficPlanner{}.plan({env, snapshot, {}, {}, options, AdmissionOptions{}}).value();
    CHECK(result.plans == baseline.plans);
    CHECK(result.reservations == baseline.reservations);
    const auto& group = result.proposals.at(0);
    REQUIRE(group.alternatives.size() == 1);
    const auto& bypass = group.alternatives.front();
    CHECK(bypass.cost.total_loss == 28898ms);
    CHECK(bypass.routes.at("R6").edges.at(1) == "n005_n029");
    CHECK(group.cost.total_loss == 218ms);
}

TEST_CASE("A 194 needs an executable exit to rely on the leading robot", "[warehouse][joint]") {
    const auto env = prepare_warehouse();
    auto snapshot = simultaneous_start(env);
    SECTION("no departure request") { snapshot.movements.pop_back(); }
    SECTION("unknown surroundings for the first grant") { snapshot.movements.back().timing->idle_surroundings.reset(); }
    SECTION("the leader cannot clear the shared area in time") { snapshot.robots.back().max_speed_mps = 0.06; }
    const auto result = calculate(env, snapshot).value();
    const auto& follower = decision(result, "R6");
    REQUIRE(follower.edges.size() > 1);
    CHECK(follower.edges.at(1) == "n005_n029");
    CHECK(follower.base_end > 1);
}

TEST_CASE("A 194 keeps a checked bypass if the budget allows a single branch", "[warehouse][joint]") {
    const auto env = prepare_warehouse();
    const auto result = calculate(env, simultaneous_start(env), 1).value();
    REQUIRE(result.proposals.size() == 1);
    const auto& group = result.proposals.front();
    CHECK(group.limited);
    CHECK(group.branches == 1);
    CHECK(group.routes.at("R6").route.edges.at(1) == "n005_n029");
}

TEST_CASE("A 194 protects n054 for every initial delivery outcome", "[warehouse][joint]") {
    const auto env = prepare_warehouse();
    const auto result = calculate(env, simultaneous_start(env)).value();
    const auto& approach = decision(result, "R6");
    const auto& departure = decision(result, "R11");
    REQUIRE(approach.base_end == 0);
    REQUIRE(approach.required.empty());
    REQUIRE(departure.base_end == 3);
    const auto& gate = result.reservations.robots.at("R11").occupancy->space;
    for (const auto outcome : {CommandOutcome::NotIssued, CommandOutcome::Rejected, CommandOutcome::Installed,
                               CommandOutcome::Unknown, CommandOutcome::Accepted}) {
        CAPTURE(outcome);
        auto feedback = test::responses(result);
        feedback.commands->at("R11") = test::receipt_for(departure, outcome, "leave");
        for (auto& [id, command] : *feedback.commands) {
            if (command.outcome != CommandOutcome::NotIssued) command.execution = ExecutionId{env.id, id, id, "move", 1};
        }
        const auto applied = TrafficPlanner{}.apply_feedback({}, result, feedback);
        REQUIRE(applied);
        const auto& next = *applied;
        const auto& route = next.reservations.robots.at("R6").route;
        CHECK_FALSE(route);
        CHECK(next.reservations.robots.at("R6").committed.empty());
        const auto stop = next.reservations.blocker("R6", gate);
        REQUIRE(stop);
        CHECK(stop->owner == "R11");
    }
}

TEST_CASE("A 194 can grant the leader alone without changing the follower's rights", "[replay]") {
    const auto result = calculate(prepare_warehouse(), restore(frame("A-194"), 15s)).value();
    const auto& leader = decision(result, "amr-05");
    REQUIRE(leader.base_end > leader.previous_end);
    auto feedback = test::responses(result, CommandOutcome::NotIssued);
    feedback.commands->at("amr-05") = test::receipt_for(leader, CommandOutcome::Installed);
    const auto state = TrafficPlanner{}.apply_feedback({}, result, feedback).value();
    CHECK(state.reservations.robots.at("amr-03") == result.reservations.robots.at("amr-03"));
    const auto& route = state.reservations.robots.at("amr-05").route;
    REQUIRE(route);
    REQUIRE(route->pending);
    CHECK(route->pending->end_visit == leader.base_end);
    CHECK(state.observations.at("amr-05").node_id == "n054");
}

TEST_CASE("B41 919 respects the opposing grant already installed after pass 918", "[replay]") {
    const auto env = prepare_warehouse();
    const auto prior = restore(frame("B41-918"), 15s);
    const auto later = restore(frame("B41-919"), 15s);
    CHECK(prior.executions.at(5).base_end == 0);
    REQUIRE(later.executions.at(5).base_end == 7);
    const auto result = calculate(env, later).value();
    CHECK(decision(result, "amr-05").required.empty());
    CHECK(decision(result, "amr-06").previous_end == 7);
    const auto& route = result.reservations.robots.at("amr-06").route;
    REQUIRE(route);
    CHECK(route->edges.at(6) == "n006_n044");
}

TEST_CASE("B41 918 keeps the search within the requested per-group budget", "[replay]") {
    const auto snapshot = restore(frame("B41-918"), 15s);
    const auto result = calculate(prepare_warehouse(), snapshot, 1).value();
    REQUIRE_FALSE(result.proposals.empty());
    for (const auto& group : result.proposals) CHECK(group.branches <= 1);
    CHECK(std::ranges::any_of(result.proposals, &GroupProposal::limited));
    std::vector<SpaceRequest> rights;
    for (const auto& plan : result.plans) {
        for (const auto& item : plan.required) rights.push_back({plan.robot_id, item});
    }
    CHECK_FALSE(result.reservations.check_batch(rights));
}

TEST_CASE("A 502 gives the same answer after an unrelated historical frame", "[replay]") {
    const auto env = prepare_warehouse();
    const auto snapshot = restore(frame("A-502"), 15s);
    const auto first = calculate(env, snapshot).value();
    REQUIRE(calculate(env, restore(frame("A-195"), 15s)));
    const auto again = calculate(env, snapshot).value();
    CHECK(first.plans == again.plans);
    CHECK(first.proposals == again.proposals);
    CHECK(first.reservations == again.reservations);
}

} // namespace
} // namespace traffic_planning_core::replay
