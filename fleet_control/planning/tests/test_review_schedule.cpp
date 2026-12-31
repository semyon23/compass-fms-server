#include "AssignmentFixture.hpp"
#include "planning/ReviewSchedule.hpp"

#include <chrono>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::maps_test {

TEST_CASE("A control check follows the configured period without starting a traffic search") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    const auto source = review(map);
    ReviewSchedule schedule{80ms, 500ms};
    CHECK(schedule.check(map, 2s) == 2080ms);
    CHECK(schedule.check(map, 2079ms) == 2080ms);
    CHECK(schedule.check(map, 2080ms) == 2160ms);
    CHECK(schedule.check(map, 2300ms) == 2380ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(map.current(source->id()));
}

TEST_CASE("A stationary observation expires once, one millisecond after the inclusive limit") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    review(map);
    const auto prior = map.state();
    ReviewSchedule schedule{1s, 500ms};
    CHECK(map.review_at() == 2200ms);
    CHECK(schedule.check(map, 2s) == 2401ms);
    CHECK(schedule.check(map, 2400ms) == 2401ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(schedule.check(map, 2401ms) == 3s);
    REQUIRE(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Assess);
    CHECK(schedule.check(map, 2500ms) == 3s);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(map.state() == prior);
}

TEST_CASE("A refresh postpones expiry without moving the next periodic check") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    const auto source = review(map);
    ReviewSchedule schedule{200ms, 500ms};
    CHECK(schedule.check(map, 2s) == 2200ms);
    auto state = fixture::reading(11);
    state.stamp.received_at += 180ms;
    const auto revision_before = map.input_revision();
    REQUIRE(map.observe(std::move(state), {fixture::arrival.wall + 180ms, 2180ms}, 500ms).value()
            == snapshots::Change::Refreshed);
    CHECK(map.input_revision() == revision_before);
    CHECK(schedule.check(map, 2180ms) == 2200ms);
    CHECK(schedule.check(map, 2401ms) == 2581ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(map.current(source->id()));
}

TEST_CASE("New evidence can remain fresh when the worker snapshot has already expired") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    ReviewSchedule schedule{200ms, 500ms};
    const auto work = map.begin(fixture::context).value();
    auto refresh = fixture::reading(11);
    refresh.stamp.received_at += 300ms;
    REQUIRE(map.observe(std::move(refresh), {fixture::arrival.wall + 300ms, 2300ms}, 500ms).value()
            == snapshots::Change::Refreshed);
    CHECK(schedule.check(map, 2300ms) == 2500ms);
    CHECK(schedule.check(map, 2401ms) == 2500ms);
    fails_with(map.finish(work->assess({256}), 2401ms), MapFailure::OutdatedResult);
    REQUIRE(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Assess);
    auto settings = fixture::context;
    settings.clock = {fixture::arrival.wall + 401ms, 2401ms};
    const auto next = map.begin(settings).value();
    REQUIRE(map.finish(next->assess({256}), 2401ms).has_value());
    CHECK(map.current(next->id()));
}

TEST_CASE("A robot deadline beyond the core heartbeat wakes the owner ahead of the next check") {
    PlanningRegistry registry;
    auto& map = add(registry);
    driving(map);
    review(map);
    const auto prior = map.state();
    ReviewSchedule schedule{1s, 500ms};
    CHECK(map.review_at() == 2200ms);
    CHECK(schedule.check(map, 2s) == 2400ms);
    CHECK(schedule.check(map, 2200ms) == 2400ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(schedule.check(map, 2400ms) == 2401ms);
    CHECK(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Assess);
    CHECK(schedule.check(map, 2400ms) == 2401ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(map.state() == prior);
}

TEST_CASE("An interruption due at the snapshot time cannot schedule itself indefinitely") {
    PlanningRegistry registry;
    auto& map = add(registry);
    driving(map);
    REQUIRE(map.observation("R6"));
    auto state = map.observation("R6")->state;
    ++state.stamp.header_id;
    state.facts.interrupted = true;
    REQUIRE(publish(map, std::move(state)) == snapshots::Change::Updated);
    review(map);
    REQUIRE(map.review_at() == 2s);
    ReviewSchedule schedule{200ms, 500ms};
    CHECK(schedule.check(map, 2s) == 2200ms);
    CHECK(schedule.check(map, 2200ms) == 2400ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
}

TEST_CASE("A crossed freshness deadline waits for the current worker and merges with other changes") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    const auto work = map.begin(fixture::context).value();
    ReviewSchedule schedule{200ms, 500ms};
    CHECK(schedule.check(map, 2s) == 2200ms);
    CHECK(schedule.check(map, 2401ms) == 2601ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    schedule.request();
    schedule.request();
    fails_with(map.finish(work->assess({256}), 2401ms), MapFailure::OutdatedResult);
    REQUIRE(schedule.enqueue_if_ready(map));
    schedule.request();
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Assess);
    CHECK_FALSE(schedule.take(map));
    CHECK_FALSE(schedule.enqueue_if_ready(map));
}

TEST_CASE("Pending traffic takes precedence over mission selection on the same map") {
    PlanningRegistry registry;
    auto& map = assignment_test::queued(registry);
    ReviewSchedule schedule{200ms, 500ms};
    schedule.request();
    REQUIRE(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Assess);
    review(map);
    schedule.request();
    REQUIRE(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Assign);
    REQUIRE(map.stage(prepare(revision)).has_value());
    schedule.request();
    REQUIRE(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Replace);
}

TEST_CASE("A periodic wake alone does not invalidate an assignment on a stationary map") {
    PlanningRegistry registry;
    auto& map = assignment_test::queued(registry);
    review(map);
    auto selection = assignment_test::choose(map);
    const auto pairs = assignment_test::proposed(selection);
    REQUIRE(pairs.size() == 1);
    ReviewSchedule schedule{200ms, 500ms};
    CHECK(schedule.check(map, 2s) == 2200ms);
    CHECK(schedule.check(map, 2200ms) == 2400ms);
    const snapshots::ClockSample now{fixture::arrival.wall + 200ms, 2200ms};
    REQUIRE(map.apply_assignments(std::move(selection), now, pairs).has_value());
    CHECK(map.binding("R6") != nullptr);
}

TEST_CASE("The control check can resume a partial selection without another traffic review") {
    PlanningRegistry registry;
    auto& map = assignment_test::queued(registry);
    review(map);
    ReviewSchedule schedule{200ms, 500ms};
    CHECK(schedule.check(map, 2s) == 2200ms);
    const auto task = map.begin_assignment(fixture::context, assignment_test::policy).value();
    int calls = 0;
    auto selection = PlanningCoordinator{}.assign(task, [&] {
        return ++calls == 1 ? assignment_test::frozen() : assignment_test::frozen() + 50ms;
    });
    REQUIRE(map.apply_assignments(std::move(selection), fixture::arrival, {}).has_value());
    REQUIRE(map.has_paused_assignment());
    CHECK(schedule.check(map, 2199ms) == 2200ms);
    CHECK_FALSE(schedule.enqueue_if_ready(map));
    CHECK(schedule.check(map, 2200ms) == 2400ms);
    REQUIRE(schedule.enqueue_if_ready(map));
    CHECK(schedule.take(map) == PlanningStep::Assign);
}

TEST_CASE("The schedule rejects invalid periods and never wraps the monotonic clock") {
    using Time = snapshots::Milliseconds;
    CHECK_THROWS_AS(ReviewSchedule(0ms, 500ms), std::invalid_argument);
    CHECK_THROWS_AS(ReviewSchedule(200ms, -1ms), std::invalid_argument);
    PlanningRegistry registry;
    auto& map = add(registry);
    ReviewSchedule schedule{200ms, 500ms};
    CHECK(schedule.check(map, Time::max() - 200ms) == Time::max());
    CHECK_FALSE(schedule.check(map, Time::max()));
    CHECK_FALSE(schedule.enqueue_if_ready(map));
}

} // namespace fleet_control::planning::maps_test
