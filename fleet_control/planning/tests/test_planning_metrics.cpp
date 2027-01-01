#include "RuntimeFixture.hpp"
#include "planning/ReviewSchedule.hpp"

#include <atomic>
#include <chrono>
#include <stdexcept>
#include <string>
#include <utility>

namespace fleet_control::planning::runtime::test {
namespace {

snapshots::ClockSample after(snapshots::Milliseconds delta) {
    return {fixture::arrival.wall + delta, fixture::arrival.elapsed + delta};
}

snapshots::Change receive(MapPlanningContext& map, snapshots::LiveState state, snapshots::Milliseconds delta) {
    state.stamp.received_at += delta;
    return map.observe(std::move(state), after(delta), fixture::context.state_timeout).value();
}

snapshots::ConfirmedMove waiting(MapPlanningContext& map) {
    snapshots::Observation sample{fixture::reading(), 1, 1900ms};
    auto move = fixture::drive(sample);
    move.issued.edges = {"ab", "bc"};
    move.issued.base_end = 0;
    move.waiting_for_release = true;
    receive(map, std::move(sample.state), 0ms);
    map.record_move(move).value();
    return move;
}

TEST_CASE("Only changed State contributes to decision latency, including coalesced arrivals") {
    PlanningRegistry registry;
    auto& map = add(registry);
    using enum snapshots::Change;
    CHECK(receive(map, fixture::reading(), 0ms) == Updated);
    CHECK(receive(map, fixture::reading(), 1ms) == Duplicate);
    CHECK(receive(map, fixture::reading(9), 2ms) == OutOfOrder);
    CHECK(receive(map, fixture::reading(11), 3ms) == Refreshed);
    auto next = fixture::reading(12);
    next.facts.node_id = "B";
    next.facts.position.x = 4.;
    CHECK(receive(map, std::move(next), 10ms) == Updated);
    auto settings = fixture::context;
    settings.clock = after(20ms);
    auto work = map.begin(settings).value();
    map.finish(work->assess({256}), after(35ms).elapsed).value();
    const auto states = map.observation_metrics().states;
    const auto& cycle = map.timeline().cycles().back();
    CHECK(cycle.id == work->id());
    CHECK(cycle.trigger == metrics::Trigger::State);
    REQUIRE(cycle.changes.size() == 1);
    CHECK(cycle.changes.at("R6").header_id == 12);
    CHECK(cycle.runtime.has_value());
    CHECK(states.received == 5);
    CHECK(states.updated == 2);
    CHECK(states.refreshed == 1);
    CHECK(states.duplicates == 1);
    CHECK(states.out_of_order == 1);
    CHECK(states.pending == 0);
    CHECK(states.state_to_decision.count == 2);
    CHECK(states.state_to_decision.minimum == 25ms);
    CHECK(states.state_to_decision.maximum == 35ms);
    CHECK(states.state_to_decision.total == 60ms);
    settings.clock = after(50ms);
    work = map.begin(settings).value();
    map.finish(work->assess({256}), settings.clock.elapsed).value();
    CHECK(map.timeline().cycles().back().changes.empty());
    CHECK(map.timeline().cycles().back().trigger == metrics::Trigger::Inputs);
    CHECK(map.observation_metrics().states.state_to_decision.count == 2);
}

TEST_CASE("Traffic samples remain attached to their own calculation when State arrives on a worker") {
    PlanningRegistry registry;
    auto& map = add(registry);
    receive(map, fixture::reading(), 0ms);
    const auto work = map.begin(fixture::context).value();
    auto changed = fixture::reading(11);
    changed.facts.position.x = 4.;
    changed.facts.node_id = "B";
    REQUIRE(receive(map, changed, 5ms) == snapshots::Change::Updated);
    fails_with(map.finish(work->assess({256}), after(10ms).elapsed), MapFailure::OutdatedResult);
    auto settings = fixture::context;
    settings.clock = after(15ms);
    const auto next = map.begin(settings).value();
    map.finish(next->assess({256}), after(20ms).elapsed).value();
    const auto& history = map.timeline().cycles();
    REQUIRE(history.size() == 2);
    CHECK(history.front().completion == metrics::Completion::Outdated);
    CHECK(history.front().changes.at("R6").header_id == 10);
    CHECK(history.back().changes.at("R6").header_id == 11);
    CHECK(history.back().completion == metrics::Completion::Applied);
}

TEST_CASE("Cycle retention is bounded per environment even without a metrics reader") {
    metrics::Timeline log;
    traffic::SnapshotId id{original, 0};
    for (std::size_t n = 0; n < metrics::Timeline::capacity + 2; ++n) {
        ++id.sequence;
        log.begin(id, fixture::arrival, metrics::Trigger::Inputs);
        log.finish(id, metrics::Completion::Applied, 1ms);
    }
    CHECK(log.cycles().size() == metrics::Timeline::capacity);
    CHECK(log.cycles().front().id.sequence == 3);
    CHECK(log.evicted() == 2);
    ++id.environment.map_version;
    log.begin(id, fixture::arrival, metrics::Trigger::Inputs);
    CHECK(log.cycles().empty());
    CHECK(log.evicted() == 0);
}

TEST_CASE("Invalid observations and map replacement cannot create a successful State latency") {
    PlanningRegistry registry;
    auto& map = add(registry);
    auto wrong = fixture::reading();
    wrong.facts.map_id = "elsewhere";
    fails_with(map.observe(wrong, fixture::arrival, 500ms), MapFailure::WrongMap);
    park(map);
    map.stage(prepare(revision)).value();
    const auto work = map.begin_replacement(fixture::context).value();
    map.finish(work->assess({256}), 2s).value();
    const auto states = map.observation_metrics().states;
    CHECK(states.received == 2);
    CHECK(states.rejected == 1);
    CHECK(states.superseded == 1);
    CHECK(states.pending == 0);
    CHECK(states.state_to_decision.count == 0);
}

TEST_CASE("One confirmed wait ends on an observed longer base in either message order") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = add(registry);
    auto move = waiting(map);
    map.record_move(move).value();
    auto state = map.observation("R6")->state;
    ++state.stamp.header_id;
    receive(map, state, 20ms);
    map.record_move(move).value();
    auto settings = fixture::context;
    settings.clock = after(25ms);
    const auto work = map.begin(settings).value();
    map.finish(work->assess({256}), settings.clock.elapsed).value();
    CHECK(map.observation_metrics().waits.started == 1);
    CHECK(map.observation_metrics().waits.active == 1);
    ++move.order_update;
    move.issued.base_end = 1;
    move.waiting_for_release = false;
    ++state.stamp.header_id;
    state.facts.order_update = move.order_update;
    state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    SECTION("State before confirmation") {
        receive(map, std::move(state), 125ms);
        CHECK(map.observation_metrics().waits.active == 1);
        map.record_move(move).value();
    }
    SECTION("confirmation before State") {
        map.record_move(move).value();
        CHECK(map.observation_metrics().waits.active == 1);
        receive(map, std::move(state), 125ms);
    }
    const auto waits = map.observation_metrics().waits;
    CHECK(waits.started == 1);
    CHECK(waits.active == 0);
    CHECK(waits.interrupted == 0);
    CHECK(waits.until_extension.count == 1);
    CHECK(waits.until_extension.total == 125ms);
}

TEST_CASE("Expiry, interruption and lost verification break an open wait without inventing a duration") {
    PlanningRegistry registry;
    auto& map = add(registry);
    waiting(map);
    auto state = map.observation("R6")->state;
    ++state.stamp.header_id;
    SECTION("expiry checked by the owner") {
        ReviewSchedule schedule{200ms, 500ms};
        (void)schedule.check(map, 2400ms);
        REQUIRE(map.observation_metrics().waits.active == 1);
        (void)schedule.check(map, 2401ms);
    }
    SECTION("interruption") {
        state.facts.interrupted = true;
        receive(map, std::move(state), 40ms);
    }
    SECTION("session mismatch") {
        ++state.stamp.session.observation_epoch;
        REQUIRE_FALSE(map.observe(std::move(state), after(40ms), 500ms));
    }
    const auto waits = map.observation_metrics().waits;
    CHECK(waits.started == 1);
    CHECK(waits.active == 0);
    CHECK(waits.interrupted == 1);
    CHECK(waits.until_extension.count == 0);
}

TEST_CASE("An old State cannot confirm a longer base or measure time through a gap") {
    PlanningRegistry registry;
    auto& map = add(registry);
    auto move = waiting(map);
    move.issued.base_end = 1;
    move.waiting_for_release = false;
    map.record_move(move).value();
    CHECK(map.observation_metrics().waits.active == 1);
    CHECK(map.observation_metrics().waits.until_extension.count == 0);

    auto state = map.observation("R6")->state;
    ++state.stamp.header_id;
    state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    receive(map, std::move(state), 600ms);
    const auto waits = map.observation_metrics().waits;
    CHECK(waits.started == 1);
    CHECK(waits.active == 0);
    CHECK(waits.interrupted == 1);
    CHECK(waits.until_extension.count == 0);
}

TEST_CASE("A release flag at the wrong node cannot start the stop counter") {
    PlanningRegistry registry;
    auto& map = add(registry);
    snapshots::Observation sample{fixture::reading(), 1, 1900ms};
    auto move = fixture::drive(sample);
    move.issued.base_end = 0;
    move.waiting_for_release = true;
    sample.state.facts.position.x = 1.;
    receive(map, std::move(sample.state), 0ms);
    map.record_move(move).value();
    CHECK(map.observation_metrics().waits.started == 0);
    CHECK_FALSE(map.begin(fixture::context));
}

TEST_CASE("Only an exhausted PBS branch budget counts as a branch limit") {
    traffic::PlanningResult result{{original, 1}, {}};
    for (const auto& id : {"R1", "R2", "R3"})
        result.proposals.push_back(traffic::GroupProposal{{id}});
    result.proposals[0].branches = 256;
    result.proposals[1].branches = 256;
    result.proposals[1].mark_branch_limit();
    result.proposals[2].branches = 256;
    result.proposals[2].limited = true;
    const auto stats = metrics::summarize(result, 1ms);
    CHECK(stats.search.groups == 3);
    CHECK(stats.search.branches == 768);
    CHECK(stats.search.branch_limits == 1);
}

TEST_CASE("A worker queued behind another map reports wait and core time separately") {
    Control control;
    Gate gate;
    std::atomic<int> ticks{};
    Calculations operations;
    operations.worker_clock = [&] { return metrics::Steady::time_point{std::chrono::milliseconds{ticks.load()}}; };
    operations.assess = [&](Calculation work, const Search& search) {
        if (work->id().environment.map_id == "floor") {
            gate.block();
            return work->assess(search);
        }
        auto core_clock = [first = true]() mutable {
            return metrics::Steady::time_point{std::exchange(first, false) ? 100ms : 103ms};
        };
        auto review = work->assess(search, core_clock);
        ticks += 7;
        return review;
    };
    auto runtime = control.start(1, std::move(operations));
    register_map(runtime);
    register_map(runtime, {"annex", 7, 2});
    Assessment floor;
    Assessment annex;
    REQUIRE(runtime.post("floor", assess(floor)));
    control.io.poll();
    REQUIRE(gate.started());
    ticks = 11;
    REQUIRE(runtime.post("annex", assess(annex)));
    control.io.poll();
    const auto queued = runtime.measurements("annex").value();
    ticks = 51;
    gate.release();
    REQUIRE(control.until([&] { return floor && annex; }));
    REQUIRE(floor->has_value());
    REQUIRE(annex->has_value());
    CHECK(queued.workload.traffic.submitted == 1);
    CHECK(queued.workload.traffic.succeeded == 0);
    const auto jobs = runtime.measurements("annex")->workload.traffic;
    CHECK(jobs.pool_wait.last == 40ms);
    CHECK(jobs.worker_time.last == 7ms);
    CHECK(jobs.core_time.last == 3ms);
    CHECK(jobs.succeeded == 1);
    CHECK(runtime.measurements("floor")->workload.traffic.worker_time.last == 51ms);
    CHECK_FALSE(runtime.measurements("unknown"));
    CHECK(control.errors.empty());
}

TEST_CASE("Unavailable measurement clocks leave planning and the control clock intact") {
    Control control;
    Calculations operations;
    operations.worker_clock = []() -> metrics::Steady::time_point { throw std::runtime_error("unavailable"); };
    operations.assess = [](Calculation work, const Search& search) {
        return work->assess(search, []() -> metrics::Steady::time_point { throw std::runtime_error("unavailable"); });
    };
    auto runtime = control.start(1, std::move(operations));
    register_map(runtime);
    Assessment reply;
    REQUIRE(runtime.post("floor", assess(reply)));
    REQUIRE(control.until([&] { return reply.has_value(); }));
    REQUIRE(reply->has_value());
    const auto jobs = runtime.measurements("floor")->workload.traffic;
    CHECK(jobs.succeeded == 1);
    CHECK(jobs.pool_wait.count == 0);
    CHECK(jobs.worker_time.count == 0);
    CHECK(jobs.core_time.count == 0);
    CHECK(control.errors.empty());
}

} // namespace
} // namespace fleet_control::planning::runtime::test
