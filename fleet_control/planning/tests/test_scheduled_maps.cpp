#include "RuntimeFixture.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace fleet_control::planning::runtime::test {
namespace {

using Replies = std::vector<MapResult<>>;

AutomaticPlanning automatic(Replies& replies) {
    return {fixture::context, {256}, [&replies](MapResult<> result) { replies.push_back(std::move(result)); }};
}

snapshots::LiveState at(std::string robot, std::string node, double x, std::uint32_t header = 10) {
    auto state = fixture::reading(header);
    state.robot.motion.robot_id = robot;
    state.robot.assignment->robot_id = robot;
    state.facts.node_id = std::move(node);
    state.facts.position.x = x;
    return state;
}

void accept(MapPlanningContext&, const std::string&, const MapResult<snapshots::Change>& result) {
    result.value();
}

} // namespace

TEST_CASE("Changing planning settings leaves the running calculation intact and refreshes the same map") {
    Gate gate;
    Control control;
    Replies replies;
    std::vector<std::pair<std::size_t, double>> observed;
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        if (observed.empty()) gate.block();
        observed.emplace_back(search.max_branches, work->admission.value().horizon.value().base_length_m);
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations));
    REQUIRE(runtime.add(prepare(original), automatic(replies)).has_value());
    REQUIRE(runtime.post("floor", Update{park}));
    control.io.poll();
    REQUIRE(gate.started());
    compass_config::Control updated;
    updated.traffic.base_length_m = 4;
    updated.traffic.base_extension_threshold_m = 2;
    updated.traffic.pbs_max_branches = 128;
    updated.traffic.max_priority_passes = 3;
    updated.traffic.planning_review_interval = 500ms;
    runtime.reconfigure(updated);
    gate.release();
    REQUIRE(control.until([&] { return replies.size() >= 2; }));
    CHECK(control.errors.empty());
    CHECK(replies.front().has_value());
    CHECK(replies.back().has_value());
    CHECK(observed == std::vector<std::pair<std::size_t, double>>{{256, 7.5}, {128, 4}});
}

TEST_CASE("Four updates during a calculation keep both R2 transitions and start one follow-up") {
    Gate gate;
    Control control;
    Replies replies;
    std::vector<std::string> events;
    std::vector<std::string> positions;
    std::atomic<int> starts{};
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        if (++starts == 1) gate.block();
        else {
            for (const auto& robot : work->inputs.traffic.robots)
                positions.push_back(robot.robot_id + robot.node_id);
        }
        return work->assess(search);
    };
    auto runtime = control.start(2, std::move(operations));
    auto network = roads();
    network.nodes.push_back({"D", {12, 0}});
    network.nodes.push_back({"E", {16, 0}});
    network.edges.push_back({"cd", "C", "D", {}, 1.});
    network.edges.push_back({"de", "D", "E", {}, 1.});
    REQUIRE(runtime.add(prepare(original, std::move(network)), automatic(replies)).has_value());
    REQUIRE(runtime.post_state(at("R1", "D", 12.), accept));
    control.io.poll();
    REQUIRE(gate.started());

    const StateReceived record = [&](auto& owner, const std::string& id, const auto& change) {
        if (change.value() != snapshots::Change::Updated) return;
        const auto* seen = owner.observation(id);
        if (seen) events.push_back(id + seen->state.facts.node_id + std::to_string(seen->sequence));
    };
    REQUIRE(runtime.post_state(at("R2", "A", 0.), record));
    REQUIRE(runtime.post_state(at("R3", "C", 8.), record));
    REQUIRE(runtime.post_state(at("R4", "E", 16.), record));
    REQUIRE(runtime.post_state(at("R2", "B", 4., 11), record));
    control.io.poll();
    CHECK(events == std::vector<std::string>{"R2A1", "R3C1", "R4E1", "R2B2"});
    CHECK(starts.load() == 1);
    CHECK(replies.empty());
    gate.release();
    REQUIRE(control.until([&] { return replies.size() >= 2; }));
    control.io.poll();
    REQUIRE(replies.size() == 2);
    fails_with(replies.front(), MapFailure::OutdatedResult);
    CHECK(replies.back().has_value());
    CHECK(positions == std::vector<std::string>{"R1D", "R2B", "R3C", "R4E"});
    CHECK(starts.load() == 2);
    CHECK(control.errors.empty());
}

TEST_CASE("An idle map includes queued events in its first snapshot without waiting for the timer") {
    Control control;
    Replies replies;
    std::size_t robots = 0;
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        robots = work->inputs.traffic.robots.size();
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations), 60s);
    REQUIRE(runtime.add(prepare(original), automatic(replies)).has_value());
    REQUIRE(runtime.post_state(at("R2", "A", 0.), accept));
    REQUIRE(runtime.post_state(at("R3", "B", 4.), accept));
    REQUIRE(runtime.post_state(at("R4", "C", 8.), accept));
    REQUIRE(control.until([&] { return !replies.empty(); }));
    CHECK(robots == 3);
    CHECK(replies.front().has_value());
    CHECK(control.errors.empty());
}

TEST_CASE("Duplicate, late and unchanged observations are delivered without another calculation") {
    Control control;
    Replies replies;
    std::vector<snapshots::Change> changes;
    std::atomic<int> starts{};
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        ++starts;
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations));
    REQUIRE(runtime.add(prepare(original), automatic(replies)).has_value());
    const StateReceived record = [&](auto&, const auto&, const auto& result) { changes.push_back(result.value()); };
    REQUIRE(runtime.post_state(fixture::reading(), record));
    REQUIRE(control.until([&] { return !replies.empty(); }));
    REQUIRE(runtime.post_state(fixture::reading(), record));
    REQUIRE(runtime.post_state(fixture::reading(9), record));
    REQUIRE(runtime.post_state(fixture::reading(11), record));
    control.io.poll();
    using enum snapshots::Change;
    CHECK(changes == std::vector<snapshots::Change>{Updated, Duplicate, OutOfOrder, Refreshed});
    CHECK(starts.load() == 1);
    CHECK(control.errors.empty());
}

TEST_CASE("The same map processes a new extension request immediately after unchanged facts") {
    Control control;
    Replies replies;
    auto runtime = control.start();
    REQUIRE(runtime.add(prepare(original), automatic(replies)).has_value());
    REQUIRE(runtime.post("floor", Update{[](auto& map) { driving(map); }}));
    REQUIRE(control.until([&] { return !replies.empty(); }));
    std::optional<snapshots::LiveState> updated_state;
    REQUIRE(runtime.post("floor", Update{[&](auto& map) {
        if (const auto* seen = map.observation("R6")) updated_state = seen->state;
    }}));
    control.io.poll();
    REQUIRE(updated_state.has_value());
    ++updated_state->stamp.header_id;
    REQUIRE(runtime.post_state(*updated_state, accept));
    control.io.poll();
    REQUIRE(replies.size() == 1);
    ++updated_state->stamp.header_id;
    updated_state->facts.extension_requested = true;
    REQUIRE(runtime.post_state(std::move(*updated_state), accept));
    REQUIRE(control.until([&] { return replies.size() >= 2; }));
    CHECK(replies.back().has_value());
    CHECK(control.errors.empty());
}

TEST_CASE("A timer wakes an otherwise quiet map for expired State and stops cleanly") {
    Control control;
    Replies replies;
    auto runtime = control.start(1, {}, 20ms);
    REQUIRE(runtime.add(prepare(original), automatic(replies)).has_value());
    REQUIRE(runtime.post_state(fixture::reading(), accept));
    REQUIRE(control.until([&] { return !replies.empty(); }));
    control.time.elapsed = 2401ms;
    control.time.wall += 401ms;
    REQUIRE(control.until([&] { return replies.size() >= 2; }));
    runtime.stop();
    control.io.run_for(1s);
    CHECK(control.io.stopped());
    CHECK(replies.size() == 2);
    CHECK(control.errors.empty());
}

TEST_CASE("Mission binding follows the traffic review and triggers one new traffic snapshot") {
    Control control;
    Replies replies;
    std::vector<std::string> order;
    Assignment assigned;
    Calculations operations;
    operations.assign = [](assignment::Work work) {
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    auto runtime = control.start(1, std::move(operations));
    auto options = automatic(replies);
    options.assessed = [&](MapResult<> result) {
        order.emplace_back("traffic");
        replies.push_back(std::move(result));
    };
    options.missions = MissionSelection{assignment_test::policy, assignment_test::proposed, [&](auto result) {
        order.emplace_back("assignment");
        assigned = std::move(result);
    }};
    REQUIRE(runtime.add(prepare(original), std::move(options)).has_value());
    REQUIRE(runtime.post("floor", Update{park}));
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    REQUIRE(control.until([&] { return replies.size() >= 2; }));
    REQUIRE(assigned.has_value());
    REQUIRE(assigned->has_value());
    REQUIRE(assigned->value().bindings.size() == 1);
    CHECK(order == std::vector<std::string>{"traffic", "assignment", "traffic"});
    REQUIRE(replies.back().has_value());
    std::shared_ptr<const movement::Review> report;
    REQUIRE(runtime.post("floor", Update{[&](MapPlanningContext& map) { report = map.movement_review(); }}));
    REQUIRE(control.until([&] { return static_cast<bool>(report); }));
    REQUIRE(report->result().proposals.size() == 1);
    CHECK(report->result().proposals.front().routes.at("R6").request_id == "M");
    const auto& result = report->result();
    REQUIRE(result.base_dependencies);
    REQUIRE(result.base_dependencies->horizon);
    CHECK(result.base_dependencies->horizon->base_length_m == 7.5);
    CHECK(result.base_dependencies->horizon->base_extension_threshold_m == 2.5);
    CHECK_FALSE(result.base_dependencies->horizon->next_state);
    REQUIRE(result.plans.size() == 1);
    CHECK(result.plans.front().decision == traffic::Decision::Start);
    CHECK(control.errors.empty());
}

TEST_CASE("The worker rechecks one interrupted movement batch before the next complete review") {
    Control control;
    Gate gate;
    Replies replies;
    Assignment assigned;
    std::shared_ptr<const traffic::DecisionValidation> checked;
    std::atomic<int> searches{};
    std::atomic<int> checks{};
    bool fail = false;
    SECTION("normal recheck") {}
    SECTION("worker failed before returning the recheck") { fail = true; }
    Calculations operations;
    operations.assign = [](assignment::Work work) {
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    operations.assess = [&](Calculation work, const Search& search) {
        if (work->to_validate) {
            ++checks;
            if (fail) throw std::runtime_error("Validation failed");
        } else if (!work->inputs.traffic.movements.empty() && ++searches == 1) {
            gate.block();
        }
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations));
    auto options = automatic(replies);
    options.missions = MissionSelection{assignment_test::policy, assignment_test::proposed,
                                       [&](auto result) { assigned = std::move(result); }};
    options.validated = [&](auto result) { checked = result.value(); };
    REQUIRE(runtime.add(prepare(original), std::move(options)).has_value());
    REQUIRE(runtime.post("floor", Update{park}));
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    REQUIRE(control.until([&] { return assigned.has_value(); }));
    REQUIRE(assigned->has_value());
    control.io.poll();
    REQUIRE(gate.started());
    REQUIRE(runtime.post_state(at("R7", "B", 4.), accept));
    control.io.poll();
    gate.release();
    REQUIRE(control.until([&] { return replies.size() >= 3; }));
    if (fail) {
        CHECK_FALSE(checked);
        CHECK(control.errors.size() == 1);
    } else {
        REQUIRE(checked);
        CHECK(checked->deferred.contains("R6"));
        CHECK(checked->schedules.empty());
        CHECK(checked->grants.empty());
        CHECK(control.errors.empty());
    }
    fails_with(replies.at(1), MapFailure::OutdatedResult);
    CHECK(replies.back().has_value());
    CHECK(checks.load() == 1);
    CHECK(searches.load() == 2);
    const auto stats = runtime.measurements("floor").value();
    CHECK(stats.workload.validation.submitted == 1);
    CHECK(stats.workload.validation.succeeded == (fail ? 0 : 1));
    CHECK(stats.workload.validation.failed == (fail ? 1 : 0));
    CHECK(stats.workload.deferred == (fail ? 0 : 1));
    CHECK(stats.workload.traffic.outdated == 1);
    CHECK(stats.workload.outdated_proposals == 1);
    CHECK(stats.workload.proposals.starts == 0);
    CHECK(stats.observations.states.pending == 0);
}

TEST_CASE("A failed worker does not spin and a change received while it ran is retained") {
    Control control;
    Gate gate;
    Replies replies;
    std::atomic<int> starts{};
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        if (++starts == 1) {
            gate.block();
            throw std::runtime_error("Worker failed");
        }
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations));
    REQUIRE(runtime.add(prepare(original), automatic(replies)).has_value());
    REQUIRE(runtime.post_state(fixture::reading(), accept));
    control.io.poll();
    REQUIRE(gate.started());
    REQUIRE(runtime.post_state(at("R6", "B", 4., 11), accept));
    control.io.poll();
    gate.release();
    REQUIRE(control.until([&] { return !replies.empty(); }));
    CHECK(replies.front().has_value());
    CHECK(starts.load() == 2);
    CHECK(control.errors.size() == 1);
}

TEST_CASE("Automatic maps isolate queues and reject manual searches and foreign State") {
    Control control;
    Replies floor;
    Replies annex;
    auto runtime = control.start(2);
    REQUIRE(runtime.add(prepare(original), automatic(floor)).has_value());
    REQUIRE(runtime.add(prepare({"annex", 7, 2}), automatic(annex)).has_value());
    Assessment manual;
    CHECK_FALSE(runtime.post("floor", assess(manual)));
    auto foreign = fixture::reading();
    foreign.facts.map_id = "unknown";
    CHECK_FALSE(runtime.post_state(std::move(foreign), accept));
    auto state = fixture::reading();
    state.facts.map_id = "annex";
    REQUIRE(runtime.post_state(std::move(state), accept));
    REQUIRE(control.until([&] { return !annex.empty(); }));
    CHECK(annex.front().has_value());
    CHECK(floor.empty());
    runtime.stop();
    CHECK_FALSE(runtime.post_state(fixture::reading(), accept));
    CHECK(control.errors.empty());
}

TEST_CASE("Stopping a busy scheduled map cancels its timer and its pending follow-up") {
    Control control;
    Gate gate;
    Replies replies;
    {
        auto runtime = control.start(1, block_floor(gate));
        REQUIRE(runtime.add(prepare(original), automatic(replies)).has_value());
        REQUIRE(runtime.post_state(fixture::reading(), accept));
        control.io.poll();
        REQUIRE(gate.started());
        REQUIRE(runtime.post_state(at("R6", "B", 4., 11), accept));
        control.io.poll();
        runtime.stop();
        gate.release();
    }
    control.io.run_for(1s);
    CHECK(replies.empty());
    CHECK(control.io.stopped());
    CHECK(control.errors.empty());
}

} // namespace fleet_control::planning::runtime::test
