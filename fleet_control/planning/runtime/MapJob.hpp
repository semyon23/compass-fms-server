#pragma once

#include "planning/runtime/PlanningRuntime.hpp"

#include <exception>
#include <functional>
#include <optional>
#include <variant>

namespace fleet_control::planning::runtime {

using Outcome = std::variant<MapReview, assignment::Review, std::exception_ptr>;

struct WorkerReply {
    Outcome result;
    std::optional<metrics::Duration> pool_wait{};
    std::optional<metrics::Duration> worker_time{};
};

struct MapJob {
    using Compute = std::function<Outcome()>;
    using Finish = std::function<void(MapPlanningContext&, const Clock&, WorkerReply)>;

    Compute calculate;
    Finish finish;
};

[[nodiscard]] std::optional<MapJob>
prepare_job(MapPlanningContext& map, Request request, const Clock& now, const Calculations& calculations,
            metrics::Workload& workload);

} // namespace fleet_control::planning::runtime
