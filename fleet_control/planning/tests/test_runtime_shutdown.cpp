#include "RuntimeFixture.hpp"

#include <atomic>
#include <chrono>
#include <exception>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::runtime::test {

TEST_CASE("A worker exception abandons its snapshot and a later assessment succeeds") {
    Control control;
    Calculations operations;
    operations.assess = [](Calculation work, const Search& search) {
        if (work->id().sequence == 1) throw std::runtime_error("Worker failed");
        return work->assess(search);
    };
    auto runtime = control.start(1, std::move(operations));
    register_map(runtime);
    Assessment failed;
    Assessment next;
    REQUIRE(runtime.post("floor", assess(failed)));
    REQUIRE(control.until([&] { return !control.errors.empty(); }));
    CHECK(control.errors.front().first == "floor");
    CHECK_THROWS_AS(std::rethrow_exception(control.errors.front().second), std::runtime_error);
    CHECK_FALSE(failed.has_value());
    REQUIRE(runtime.post("floor", assess(next)));
    REQUIRE(control.until([&] { return next.has_value(); }));
    CHECK(next->has_value());
    CHECK(control.errors.size() == 1);
    const auto jobs = runtime.measurements("floor")->workload.traffic;
    CHECK(jobs.submitted == 2);
    CHECK(jobs.failed == 1);
    CHECK(jobs.succeeded == 1);
    CHECK(jobs.worker_time.count == 2);
    CHECK(jobs.core_time.count == 1);
}

TEST_CASE("A failed selection releases the exact task and preserves the queued mission") {
    Control control;
    Calculations operations;
    operations.assign = [](assignment::Work work) {
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    auto runtime = control.start(1, std::move(operations));
    register_map(runtime);
    Assignment failed;
    Assignment next;
    auto first = assign(failed);
    first.select = [](const auto&) -> Candidates { throw std::runtime_error("Selection failed"); };
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    REQUIRE(runtime.post("floor", std::move(first)));
    REQUIRE(control.until([&] { return !control.errors.empty(); }));
    CHECK_FALSE(failed.has_value());
    REQUIRE(runtime.post("floor", assign(next)));
    REQUIRE(control.until([&] { return next.has_value(); }));
    REQUIRE(next->has_value());
    CHECK(next->value().bindings.size() == 1);
    CHECK(control.errors.size() == 1);
}

TEST_CASE("Stopping idle maps closes every receiver and rejects further requests") {
    Control control;
    auto runtime = control.start();
    register_map(runtime);
    register_map(runtime, {"annex", 7, 2});
    control.io.poll();
    runtime.stop();
    runtime.stop();
    CHECK_FALSE(runtime.post("floor", Update{park}));
    CHECK_THROWS_AS(runtime.add(prepare({"other", 1, 1})), std::logic_error);
    control.io.run_for(1s);
    CHECK(control.io.stopped());
    CHECK(control.errors.empty());
}

TEST_CASE("Shutdown drops queued work and late results while a running worker exits normally") {
    Control control;
    Gate gate;
    std::atomic<int> starts{};
    std::atomic<int> returns{};
    bool changed = false;
    Assessment floor;
    Assessment annex;
    Calculations operations;
    operations.assess = [&](Calculation work, const Search& search) {
        ++starts;
        if (work->id().environment.map_id == "floor") gate.block();
        auto result = work->assess(search);
        ++returns;
        return result;
    };
    {
        auto runtime = control.start(1, std::move(operations));
        register_map(runtime);
        register_map(runtime, {"annex", 7, 2});
        REQUIRE(runtime.post("floor", assess(floor)));
        control.io.poll();
        REQUIRE(gate.started());
        REQUIRE(runtime.post("annex", assess(annex)));
        control.io.poll();
        REQUIRE(runtime.post("floor", Update{[&](auto&) { changed = true; }}));
        runtime.stop();
        gate.release();
    }
    control.io.run_for(1s);
    CHECK(control.io.stopped());
    CHECK(starts.load() == 1);
    CHECK(returns.load() == 1);
    CHECK_FALSE(floor.has_value());
    CHECK_FALSE(annex.has_value());
    CHECK_FALSE(changed);
    CHECK(control.errors.empty());
}

TEST_CASE("Destroying the runtime before the first event does not require polling Control") {
    Control control;
    bool changed = false;
    {
        auto runtime = control.start();
        register_map(runtime);
        REQUIRE(runtime.post("floor", Update{[&](auto&) { changed = true; }}));
    }
    control.io.run_for(1s);
    CHECK(control.io.stopped());
    CHECK_FALSE(changed);
    CHECK(control.errors.empty());
}

} // namespace fleet_control::planning::runtime::test
