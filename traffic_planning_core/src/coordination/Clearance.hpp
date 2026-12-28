#pragma once

#include "coordination/IndividualRoutes.hpp"

namespace traffic_planning_core::coordination {

using Transfers = std::vector<PriorityTransfer>;

// Обязательные зависимости подтверждены занятостью. Пробный порядок PBS сам по себе их не создаёт.
class Clearance {
public:
    Clearance(const Starts& starts, const Members& members);

    const std::vector<ClearPath>& requests() const { return requests_; }
    bool deferred(const std::string& robot) const;
    std::optional<Transfers> evaluate(const Paths& paths) const;

private:
    struct Chain {
        PassageKey source;
        std::string executor;
        ReservationSpace required;
        MissionPriority priority;
        MissionPriority own;
    };
    std::vector<ClearPath> requests_;
    std::vector<Chain> chains_;
};

} // namespace traffic_planning_core::coordination
