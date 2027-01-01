#include "RuntimeFixture.hpp"

#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace fleet_control::planning::runtime::test {

TEST_CASE("Control keeps the base thresholds independent of review frequency and assignment budget") {
    compass_config::Control control;
    control.monitoring.state_timeout = 4s;
    control.traffic = {11., 3., 256, 1500ms, .35, 4, 200ms, 2};
    control.missions.assignment_time_limit = 50ms;
    const auto cycle = movement_cycle(control, "dispatch", .2, [](MapResult<>) {});
    CHECK(cycle.settings.dispatch_instance == "dispatch");
    CHECK(cycle.settings.state_timeout == 4s);
    CHECK(cycle.settings.minimum_robot_gap_m == .35);
    CHECK(cycle.settings.idle_tolerance_m == .2);
    CHECK(cycle.settings.start_position_tolerance_m == .30);
    control.traffic.start_position_tolerance_m = .07;
    CHECK(movement_cycle(control, "dispatch", .2, [](MapResult<>) {}).settings.start_position_tolerance_m == .07);
    CHECK(cycle.search == Search{256, 1500ms, 4});
    CHECK(base_horizon(control.traffic) == traffic::BaseHorizon{11., 3.});
    control.traffic.planning_review_interval = 1s;
    CHECK(base_horizon(control.traffic) == traffic::BaseHorizon{11., 3.});
    CHECK_FALSE(cycle.commands);
}

TEST_CASE("Auto reserves one hardware thread when possible and an explicit pool size wins") {
    CHECK(worker_count(std::nullopt, 0) == 1);
    CHECK(worker_count(std::nullopt, 1) == 1);
    CHECK(worker_count(std::nullopt, 8) == 7);
    CHECK(worker_count(3, 2) == 3);
    CHECK_THROWS_AS(worker_count(0, 8), std::invalid_argument);
}

TEST_CASE("Attaching the editor's registry keeps the same map and drops events after removal") {
    Control control;
    auto runtime = control.start();
    auto& registry = runtime.registry();
    fails_with(runtime.attach("floor", {}), MapFailure::WrongMap);
    registry.add(prepare(original)).value();
    auto* prepared = registry.find("floor");
    runtime.attach("floor", {}).value();
    fails_with(runtime.attach("floor", {}), MapFailure::DuplicateMap);
    bool same = false;
    REQUIRE(runtime.post("floor", Update{[&](auto& map) { same = &map == prepared; }}));
    REQUIRE(control.until([&] { return same; }));
    bool stale = false;
    REQUIRE(runtime.post("floor", Update{[&](auto&) { stale = true; }}));
    REQUIRE(registry.remove_empty("floor"));
    runtime.detach("floor");
    CHECK_FALSE(runtime.post("floor", Update{park}));
    register_map(runtime, updated);
    bool replaced = false;
    REQUIRE(runtime.post("floor", Update{[&](auto& map) { replaced = map.environment().id == updated; }}));
    REQUIRE(control.until([&] { return replaced; }));
    CHECK_FALSE(stale);
    CHECK(control.errors.empty());
}

TEST_CASE("Duplicate registration preserves the original loop and unknown maps reject requests") {
    Control control;
    auto runtime = control.start();
    register_map(runtime);
    fails_with(runtime.add(prepare(updated)), MapFailure::DuplicateMap);
    CHECK_FALSE(runtime.post("annex", Update{park}));
    std::optional<traffic::EnvironmentId> active;
    REQUIRE(runtime.post("floor", Update{[&](auto& map) { active = map.environment().id; }}));
    REQUIRE(control.until([&] { return active.has_value(); }));
    CHECK(*active == original);
    CHECK(control.errors.empty());
}

TEST_CASE("The second map completes first while the first worker is held") {
    Gate gate;
    Control control;
    auto runtime = control.start(2, block_floor(gate));
    register_map(runtime);
    register_map(runtime, {"annex", 7, 2});
    Assessment floor;
    Assessment annex;
    REQUIRE(runtime.post("floor", assess(floor)));
    control.io.poll();
    REQUIRE(gate.started());
    REQUIRE(runtime.post("annex", assess(annex)));
    const bool independent = control.until([&] { return annex.has_value(); });
    gate.release();
    REQUIRE(independent);
    CHECK(annex->has_value());
    CHECK_FALSE(floor.has_value());
    REQUIRE(control.until([&] { return floor.has_value(); }));
    CHECK(floor->has_value());
    CHECK(control.errors.empty());
}

TEST_CASE("Two owners share a single configured worker and both keep receiving updates") {
    Gate gate;
    Control control;
    auto runtime = control.start(1, block_floor(gate));
    register_map(runtime);
    register_map(runtime, {"annex", 7, 2});
    Assessment floor;
    Assessment annex;
    REQUIRE(runtime.post("floor", assess(floor)));
    control.io.poll();
    REQUIRE(gate.started());
    REQUIRE(runtime.post("annex", assess(annex)));
    int running = 0;
    for (const auto* id : {"floor", "annex"}) {
        REQUIRE(runtime.post(id, Update{[&](auto& map) { if (map.running()) ++running; }}));
    }
    control.io.poll();
    CHECK(running == 2);
    CHECK_FALSE(annex.has_value());
    gate.release();
    REQUIRE(control.until([&] { return floor && annex; }));
    CHECK(floor->has_value());
    CHECK(annex->has_value());
    CHECK(control.errors.empty());
}

TEST_CASE("Traffic excludes another assessment and assignment without blocking a queue change") {
    Gate gate;
    Control control;
    auto runtime = control.start(2, block_floor(gate));
    register_map(runtime);
    Assessment first;
    Assessment second;
    Assignment selection;
    REQUIRE(runtime.post("floor", assess(first)));
    control.io.poll();
    REQUIRE(gate.started());
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    REQUIRE(runtime.post("floor", assess(second)));
    REQUIRE(runtime.post("floor", assign(selection)));
    control.io.poll();
    gate.release();
    REQUIRE(second.has_value());
    REQUIRE(selection.has_value());
    fails_with(*second, MapFailure::Running);
    fails_with(*selection, MapFailure::Running);
    REQUIRE(control.until([&] { return first.has_value(); }));
    fails_with(*first, MapFailure::OutdatedResult);
    CHECK(control.errors.empty());
}

TEST_CASE("An assignment holds the slot until the owner checks the result against the staged revision") {
    Gate gate;
    Control control;
    Calculations operations;
    operations.assign = [&](assignment::Work work) {
        gate.block();
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    auto runtime = control.start(2, std::move(operations));
    register_map(runtime);
    Assignment selection;
    Assessment blocked;
    Assessment replaced;
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    REQUIRE(runtime.post("floor", assign(selection)));
    control.io.poll();
    REQUIRE(gate.started());
    REQUIRE(runtime.post("floor", Update{[](auto& map) { map.stage(prepare(revision)).value(); }}));
    REQUIRE(runtime.post("floor", assess(blocked, Target::Replacement)));
    control.io.poll();
    gate.release();
    REQUIRE(blocked.has_value());
    fails_with(*blocked, MapFailure::Running);
    REQUIRE(control.until([&] { return selection.has_value(); }));
    fails_with(*selection, MapFailure::OutdatedResult);
    REQUIRE(runtime.post("floor", assess(replaced, Target::Replacement)));
    REQUIRE(control.until([&] { return replaced.has_value(); }));
    REQUIRE(replaced->has_value());
    bool activated = false;
    REQUIRE(runtime.post("floor", Update{[&](auto& map) {
        activated = map.environment().id == revision && !map.binding("R6");
    }}));
    control.io.poll();
    CHECK(activated);
    const auto workload = runtime.measurements("floor")->workload;
    CHECK(workload.replacement.succeeded == 1);
    CHECK(workload.assignment.outdated == 1);
    CHECK(workload.traffic.submitted == 0);
    CHECK(control.errors.empty());
}

TEST_CASE("Only the Control thread selects assignment pairs and applies the worker result") {
    Control control;
    std::thread::id worker;
    std::thread::id selector;
    std::thread::id completion;
    Calculations operations;
    operations.assign = [&](assignment::Work work) {
        worker = std::this_thread::get_id();
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    auto runtime = control.start(1, std::move(operations));
    register_map(runtime);
    Assignment reply;
    auto request = assign(reply);
    request.select = [&](const auto& review) {
        selector = std::this_thread::get_id();
        return assignment_test::proposed(review);
    };
    request.complete = [&](auto result) {
        completion = std::this_thread::get_id();
        reply = std::move(result);
    };
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    REQUIRE(runtime.post("floor", std::move(request)));
    REQUIRE(control.until([&] { return reply.has_value(); }));
    REQUIRE(reply->has_value());
    REQUIRE(reply->value().bindings.size() == 1);
    CHECK(reply->value().bindings.front().mission.mission_id == "M");
    CHECK(selector == std::this_thread::get_id());
    CHECK(completion == selector);
    CHECK(worker != selector);
    CHECK(control.errors.empty());
}

TEST_CASE("A new State reaches the owner while a worker still sees the previous node") {
    Gate gate;
    Control control;
    std::string snapshot_node;
    std::string current_node;
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        gate.block();
        snapshot_node = work->inputs.traffic.robots.at(0).node_id;
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations));
    register_map(runtime);
    Assessment reply;
    REQUIRE(runtime.post("floor", assess(reply)));
    control.io.poll();
    REQUIRE(gate.started());
    REQUIRE(runtime.post("floor", Update{[&](auto& map) {
        auto state = fixture::reading(11);
        state.facts.node_id = "B";
        state.facts.position.x = 4.;
        publish(map, std::move(state));
        if (const auto* seen = map.observation("R6")) current_node = seen->state.facts.node_id;
    }}));
    control.io.poll();
    gate.release();
    CHECK(current_node == "B");
    REQUIRE(control.until([&] { return reply.has_value(); }));
    CHECK(snapshot_node == "A");
    fails_with(*reply, MapFailure::OutdatedResult);
    CHECK(control.errors.empty());
}

TEST_CASE("A fresh clock sample on completion prevents applying expired observations") {
    Control control;
    Gate gate;
    auto runtime = control.start(1, block_floor(gate));
    register_map(runtime);
    Assessment reply;
    REQUIRE(runtime.post("floor", assess(reply)));
    control.io.poll();
    REQUIRE(gate.started());
    control.time.elapsed += 1s;
    gate.release();
    REQUIRE(control.until([&] { return reply.has_value(); }));
    fails_with(*reply, MapFailure::UnverifiedProtection);
    CHECK(control.errors.empty());
}

} // namespace fleet_control::planning::runtime::test
