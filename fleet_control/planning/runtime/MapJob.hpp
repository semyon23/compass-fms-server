#pragma once

#include "planning/runtime/PlanningRuntime.hpp"

#include <exception>
#include <functional>
#include <optional>
#include <variant>

namespace fleet_control::planning::runtime {

using Outcome = std::variant<MapReview, assignment::Review, std::exception_ptr>;

struct MapJob {
    using Compute = std::function<Outcome()>;
    using Finish = std::function<void(MapPlanningContext&, const Clock&, Outcome)>;

    Compute calculate;
    Finish finish;
};

[[nodiscard]] std::optional<MapJob>
prepare_job(MapPlanningContext& map, Request request, const Clock& now, const Calculations& calculations);

} // namespace fleet_control::planning::runtime
