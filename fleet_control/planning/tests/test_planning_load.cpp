#include "RuntimeFixture.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace fleet_control::planning::runtime::test {
namespace {

using Replies = std::vector<MapResult<>>;

AutomaticPlanning scheduled(Replies& replies) {
    return {fixture::context, {256}, [&replies](MapResult<> result) { replies.push_back(std::move(result)); }};
}

Calculations frozen_assignment() {
    Calculations operations;
    operations.assign = [](assignment::Work work) {
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    return operations;
}

AutomaticPlanning with_missions(Replies& replies, Assignment& assigned) {
    auto options = scheduled(replies);
    options.missions = MissionSelection{assignment_test::policy, assignment_test::proposed,
                                       [&assigned](auto result) { assigned = std::move(result); }};
    return options;
}

void advance_clock(Control& control, snapshots::Milliseconds elapsed) {
    control.time.elapsed += elapsed;
    control.time.wall += elapsed;
}

void accept(MapPlanningContext&, const std::string&, const MapResult<snapshots::Change>& change) {
    change.value();
}

traffic::NetworkDefinition lanes(int count) {
    traffic::NetworkDefinition graph;
    for (int i = 0; i < count; ++i) {
        const auto n = std::to_string(i);
        const auto y = i * 6.;
        graph.nodes.insert(graph.nodes.end(), {{"A" + n, {0, y}}, {"B" + n, {3, y}},
                                               {"C" + n, {6, y}}, {"D" + n, {9, y}}});
        graph.edges.insert(graph.edges.end(), {{"ab" + n, "A" + n, "B" + n, {}, 1.},
                                               {"bc" + n, "B" + n, "C" + n, {}, 1.},
                                               {"cd" + n, "C" + n, "D" + n, {}, 1.}});
    }
    return graph;
}

snapshots::LiveState at_start(int lane) {
    const auto n = std::to_string(lane);
    auto state = fixture::reading();
    state.robot.motion.robot_id = "R" + n;
    state.robot.assignment->robot_id = "R" + n;
    state.facts.node_id = "A" + n;
    state.facts.position.y = lane * 6.;
    return state;
}

void queue_work(PlanningRuntime& runtime, int count) {
    snapshots::MissionQueue queue;
    for (int i = 0; i < count; ++i) {
        const auto n = std::to_string(i);
        queue.missions.push_back(assignment_test::request("M" + n, "D" + n, "R" + n));
        REQUIRE(runtime.post_state(at_start(i), [](auto& map, const auto& id, const auto& change) {
            change.value();
            map.set_access(id, fixture::available()).value();
        }));
    }
    REQUIRE(runtime.post("floor", Update{[queue = std::move(queue)](auto& map) mutable {
        map.set_queue(std::move(queue));
    }}));
}

enum class Progress { AtStart, Requested, AtB };

// Входные данные от условного Dispatch. Предложение ядра само не устанавливает base.
void confirm_path(PlanningRuntime& runtime, int lane, Progress progress = Progress::AtStart) {
    const auto n = std::to_string(lane);
    snapshots::Observation sample{at_start(lane), 2, 1900ms};
    auto move = fixture::drive(sample);
    sample.state.stamp.header_id = progress == Progress::AtStart ? 11 : 12;
    sample.state.facts.extension_requested = progress == Progress::Requested;
    move.issued.id.robot_id = "R" + n;
    move.issued.id.order_id = sample.state.facts.order_id = "M" + n + "-s0";
    move.mission_id = sample.state.facts.mission_id = "M" + n;
    move.issued.origin = move.confirmed_node = "A" + n;
    move.issued.edges = {"ab" + n, "bc" + n, "cd" + n};
    move.issued.base_end = 2;
    sample.state.facts.next_edge = snapshots::ReleasedEdge{"ab" + n, 1};
    if (progress == Progress::AtB) {
        sample.state.stamp.received_at += 3s;
        sample.state.facts.node_id = move.confirmed_node = "B" + n;
        move.confirmed_visit = 1;
        sample.state.facts.node_sequence = 2;
        sample.state.facts.position.x = 3.;
        sample.state.facts.next_edge = snapshots::ReleasedEdge{"bc" + n, 3};
        sample.state.facts.driving = true;
        sample.state.facts.speed_mps = 1.;
    }
    REQUIRE(runtime.post_state(std::move(sample.state), [move](auto& map, const auto&, const auto& change) {
        change.value();
        map.record_move(move).value();
    }));
}

TEST_CASE("A burst of assigned robots needs only one new base check on an independent road", "[planning-load]") {
    for (const int count : {10, 20, 50, 100}) {
        CAPTURE(count);
        Control control;
        Replies replies;
        Assignment assigned;
        auto runtime = control.start(1, frozen_assignment());
        REQUIRE(runtime.add(prepare(original, lanes(count)), with_missions(replies, assigned)).has_value());
        queue_work(runtime, count);
        REQUIRE(control.until([&] { return replies.size() >= 2; }, 60s));
        REQUIRE(assigned);
        REQUIRE(assigned->has_value());
        REQUIRE(assigned->value().bindings.size() == count);
        REQUIRE(replies.back().has_value());
        const auto initial = runtime.measurements("floor").value();
        CHECK(initial.workload.assignment.succeeded == 1);
        CHECK(initial.workload.traffic.succeeded == 2);
        CHECK(initial.workload.proposals.starts == count);

        advance_clock(control, 10ms);
        for (int i = 0; i < count; ++i) confirm_path(runtime, i);
        REQUIRE(control.until([&] { return replies.size() >= 3; }, 60s));
        REQUIRE(replies.back().has_value());
        const auto before = runtime.measurements("floor").value();
        CHECK(before.workload.search.extension_checks == count);
        CHECK(before.workload.proposals.extensions == 0);

        advance_clock(control, 5ms);
        confirm_path(runtime, 0, Progress::Requested);
        REQUIRE(control.until([&] { return replies.size() >= 4; }, 60s));
        REQUIRE(replies.back().has_value());
        const auto after = runtime.measurements("floor").value();
        CHECK(after.observations.states.received == 2 * count + 1);
        CHECK(after.observations.states.state_to_decision.count == 2 * count + 1);
        CHECK(after.workload.traffic.submitted == 4);
        CHECK(after.workload.traffic.outdated == 0);
        CHECK(after.workload.search.extension_checks == before.workload.search.extension_checks + 1);
        CHECK(after.workload.proposals.extensions == 1);
        CHECK(after.workload.proposals.remaining_m.count == 1);
        CHECK(after.workload.proposals.remaining_m.last == 6.);
        CHECK(after.observations.waits.started == 0);
        CHECK(control.errors.empty());
    }
}

TEST_CASE("The last State before the boundary prompts an extension while the robot is moving") {
    Control control;
    Replies replies;
    Assignment assigned;
    std::shared_ptr<const movement::Review> report;
    auto runtime = control.start(1, frozen_assignment());
    auto options = with_missions(replies, assigned);
    options.settings.state_timeout = 10s;
    REQUIRE(runtime.add(prepare(original, lanes(1)), std::move(options)).has_value());
    queue_work(runtime, 1);
    REQUIRE(control.until([&] { return replies.size() >= 2; }));
    REQUIRE(assigned);
    REQUIRE(assigned->has_value());
    confirm_path(runtime, 0);
    REQUIRE(control.until([&] { return replies.size() >= 3; }));
    REQUIRE(replies.back().has_value());
    CHECK(runtime.measurements("floor")->workload.proposals.extensions == 0);

    advance_clock(control, 3s);
    confirm_path(runtime, 0, Progress::AtB);
    REQUIRE(control.until([&] { return replies.size() >= 4; }));
    REQUIRE(replies.back().has_value());
    REQUIRE(runtime.post("floor", Update{[&](MapPlanningContext& map) { report = map.movement_review(); }}));
    REQUIRE(control.until([&] { return static_cast<bool>(report); }));
    const auto& result = report->result();
    REQUIRE(result.motion.size() == 1);
    const auto& signal = result.motion.front().base_review;
    REQUIRE(signal);
    CHECK_FALSE(signal->requested);
    CHECK_FALSE(signal->threshold_reached);
    CHECK(signal->last_chance());
    REQUIRE(result.plans.size() == 1);
    CHECK(result.plans.front().decision == traffic::Decision::Extend);
    CHECK(result.plans.front().previous_end == 2);
    CHECK(result.plans.front().base_end == 3);
    const auto stats = runtime.measurements("floor").value();
    CHECK(stats.workload.proposals.extensions == 1);
    CHECK(stats.workload.proposals.remaining_m.last == 3.);
    CHECK(stats.observations.waits.started == 0);
    CHECK(control.errors.empty());
}

TEST_CASE("A busy map keeps every arrival until a current decision while a second map continues") {
    Control control;
    Gate gate;
    Replies floor;
    Replies annex;
    std::atomic<int> starts{};
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        if (work->id().environment.map_id == "floor" && ++starts == 1) gate.block();
        return work->assess(search);
    };
    auto runtime = control.start(2, std::move(operations));
    REQUIRE(runtime.add(prepare(original), scheduled(floor)).has_value());
    REQUIRE(runtime.add(prepare({"annex", 7, 2}), scheduled(annex)).has_value());
    REQUIRE(runtime.post_state(fixture::reading(), accept));
    control.io.poll();
    REQUIRE(gate.started());

    advance_clock(control, 15ms);
    auto state = fixture::reading();
    state.robot.motion.robot_id = "R2";
    state.robot.assignment->robot_id = "R2";
    state.facts.node_id = "B";
    state.facts.position.x = 4.;
    REQUIRE(runtime.post_state(state, accept));
    advance_clock(control, 10ms);
    ++state.stamp.header_id;
    state.facts.node_id = "C";
    state.facts.position.x = 8.;
    REQUIRE(runtime.post_state(state, accept));
    auto other = fixture::reading();
    other.facts.map_id = "annex";
    REQUIRE(runtime.post_state(std::move(other), accept));
    REQUIRE(control.until([&] { return !annex.empty(); }));
    control.io.poll();
    REQUIRE(annex.front().has_value());
    const auto queued = runtime.measurements("floor").value();
    CHECK(queued.observations.states.pending == 3);
    CHECK(queued.observations.states.state_to_decision.count == 0);
    CHECK(queued.workload.traffic.submitted == 1);
    CHECK(runtime.measurements("annex")->observations.states.received == 1);
    CHECK(runtime.measurements("annex")->workload.traffic.succeeded == 1);

    advance_clock(control, 35ms);
    gate.release();
    REQUIRE(control.until([&] { return floor.size() >= 2; }));
    fails_with(floor.front(), MapFailure::OutdatedResult);
    REQUIRE(floor.back().has_value());
    const auto done = runtime.measurements("floor").value();
    CHECK(done.workload.traffic.submitted == 2);
    CHECK(done.workload.traffic.outdated == 1);
    CHECK(done.workload.traffic.succeeded == 1);
    CHECK(done.observations.states.pending == 0);
    CHECK(done.observations.states.state_to_decision.count == 3);
    CHECK(done.observations.states.state_to_decision.maximum == 60ms);
    CHECK(done.observations.states.state_to_decision.minimum == 35ms);
    CHECK(done.observations.states.state_to_decision.total == 140ms);
    CHECK(runtime.measurements("annex")->workload.traffic.outdated == 0);
    CHECK(control.errors.empty());
}

TEST_CASE("A wait beginning and ending between two snapshots is measured exactly once") {
    Control control;
    Gate gate;
    Replies replies;
    std::atomic<int> starts{};
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        if (++starts == 1) gate.block();
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations));
    REQUIRE(runtime.add(prepare(original), scheduled(replies)).has_value());
    REQUIRE(runtime.post_state(fixture::reading(), accept));
    control.io.poll();
    REQUIRE(gate.started());

    snapshots::Observation sample{fixture::reading(11), 2, 1900ms};
    auto move = fixture::drive(sample);
    move.issued.base_end = 0;
    move.waiting_for_release = true;
    const auto confirm = [&] {
        REQUIRE(runtime.post_state(sample.state, [move](auto& map, const auto&, const auto& change) {
            change.value();
            map.record_move(move).value();
        }));
    };
    advance_clock(control, 15ms);
    sample.state.stamp.received_at += 15ms;
    confirm();
    advance_clock(control, 120ms);
    ++sample.state.stamp.header_id;
    sample.state.stamp.received_at += 120ms;
    move.issued.base_end = 1;
    move.waiting_for_release = false;
    sample.state.facts.order_update = ++move.order_update;
    sample.state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    confirm();
    control.io.poll();
    const auto waiting = runtime.measurements("floor")->observations.waits;
    gate.release();
    REQUIRE(control.until([&] { return replies.size() >= 2; }));
    REQUIRE(replies.back().has_value());
    CHECK(waiting.started == 1);
    CHECK(waiting.active == 0);
    CHECK(waiting.until_extension.count == 1);
    CHECK(waiting.until_extension.last == 120ms);
    CHECK(runtime.measurements("floor")->observations.waits.started == 1);
    CHECK(runtime.measurements("floor")->workload.traffic.submitted == 2);
    CHECK(control.errors.empty());
}

} // namespace
} // namespace fleet_control::planning::runtime::test
