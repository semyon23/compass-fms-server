#pragma once

#include "RouteOption.hpp"
#include "TimeBudget.hpp"
#include "model/AssignmentProblem.hpp"

#include <map>
#include <span>

namespace mission_planning_core::estimation {

struct MissionRoutes {
    QueueRank rank;
    WaitReason unavailable;
    std::map<std::string, RouteOption> by_resource;
};

struct EstimateBatch {
    AssignmentResource resource;
    std::map<std::string, MissionRoutes> missions;
    std::vector<Candidate> missing;

    [[nodiscard]] std::vector<RouteOption> best_approaches(std::span<const QueueEntry> group,
                                                           TimeBudget budget) const;
};

class EstimateSelector {
public:
    [[nodiscard]] EstimateBatch collect(const AssignmentProblem& problem,
                                        std::span<const PairEstimate> estimates, TimeBudget budget) const;

    [[nodiscard]] std::vector<Candidate> refinements(const EstimateBatch& batch,
                                                     std::span<const QueueEntry> queue,
                                                     std::span<const RouteOption> selected) const;
};

} // namespace mission_planning_core::estimation
