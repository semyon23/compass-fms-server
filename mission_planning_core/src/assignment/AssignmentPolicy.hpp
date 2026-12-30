#pragma once

#include "algorithms/MinCostMaxFlow.hpp"
#include "estimation/RouteOption.hpp"
#include "mission_planning_core/AssignmentResult.hpp"

#include <span>

namespace mission_planning_core::assignment {

class AssignmentPolicy {
public:
    using Cost = algorithms::MinCostMaxFlow::Cost;

    AssignmentPolicy(std::span<const QueueEntry> queue, std::size_t resource_count,
                     std::span<const estimation::RouteOption> routes);

    [[nodiscard]] const Cost& mission_cost(std::size_t mission) const;
    [[nodiscard]] Cost route_cost(std::size_t mission, std::size_t resource, const ApproachCost& route) const;

private:
    int distance_exponent_{};
    Cost time_unit_;
    Cost distance_unit_;
    std::vector<Cost> mission_costs_;
    std::vector<Cost> resource_units_;
};

} // namespace mission_planning_core::assignment
