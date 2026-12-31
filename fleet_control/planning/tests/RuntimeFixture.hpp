#pragma once

#include "AssignmentFixture.hpp"
#include "MapFixture.hpp"
#include "compass_config/FmsConfig.hpp"
#include "planning/runtime/PlanningRuntime.hpp"

#include <boost/asio/io_context.hpp>
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdint>
#include <exception>
#include <optional>
#include <semaphore>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fleet_control::planning::runtime::test {

using namespace maps_test;
using namespace std::chrono_literals;

// Ограничено только ожидание теста при ошибке. Порядок задают сигналы.
class Gate {
public:
    void block() {
        started_.release();
        if (!resume_.try_acquire_for(10s)) throw std::runtime_error("Worker still blocked");
    }

    bool started() { return started_.try_acquire_for(5s); }
    void release() { resume_.release(); }

private:
    std::binary_semaphore started_{0};
    std::binary_semaphore resume_{0};
};

struct Control {
    boost::asio::io_context io{1};
    snapshots::ClockSample time{fixture::arrival};
    std::vector<std::pair<std::string, std::exception_ptr>> errors;

    PlanningRuntime start(std::uint32_t threads = 1, Calculations calculations = {},
                          snapshots::Milliseconds interval = 200ms) {
        compass_config::Traffic settings;
        settings.base_length_m = 7.5;
        settings.base_extension_threshold_m = 2.5;
        settings.planning_threads = threads;
        settings.planning_review_interval = interval;
        return PlanningRuntime{io, settings, [this] { return time; },
                               [this](std::string_view id, std::exception_ptr error) {
                                   errors.emplace_back(id, error);
                               }, std::move(calculations)};
    }

    template<class Predicate>
    bool until(Predicate ready, std::chrono::seconds timeout = 5s) {
        const auto limit = std::chrono::steady_clock::now() + timeout;
        while (!ready()) {
            if (std::chrono::steady_clock::now() >= limit || !io.run_one_until(limit)) return ready();
        }
        return true;
    }
};

inline void register_map(PlanningRuntime& runtime, const traffic::EnvironmentId& id = original) {
    REQUIRE(runtime.add(prepare(id)).has_value());
    REQUIRE(runtime.post(id.map_id, Update{park}));
}

inline void queue_mission(MapPlanningContext& map) {
    map.set_queue({{assignment_test::request("M", "B")}, {}});
}

using Assessment = std::optional<MapResult<>>;
using Assignment = std::optional<MapResult<assignment::Applied>>;

inline Assess assess(Assessment& reply, Target target = Target::Active) {
    return {fixture::context, {256}, [&reply](auto result) { reply = std::move(result); }, target};
}

inline Assign assign(Assignment& reply) {
    return {fixture::context, assignment_test::policy, assignment_test::proposed,
            [&reply](auto result) { reply = std::move(result); }};
}

inline Calculations block_floor(Gate& gate) {
    Calculations operations;
    operations.assess = [&gate](Calculation work, const Search& search) {
        if (work->id().environment.map_id == "floor") gate.block();
        return work->assess(search);
    };
    return operations;
}

} // namespace fleet_control::planning::runtime::test
