#pragma once

#include "coordination/Clearance.hpp"

namespace traffic_planning_core::coordination {

struct PassageRank {
    bool protected_turn{};
    MissionPriority priority{};
    Milliseconds waiting{};
    bool continuing{};
    bool operator==(const PassageRank&) const = default;
    std::strong_ordering operator<=>(const PassageRank& other) const;
};

using PriorityLoss = std::pair<PassageRank, Milliseconds>;
using PriorityCost = std::vector<PriorityLoss>;

class PriorityPolicy {
public:
    PriorityPolicy(const PlanningRequest& request, const ReservationTable& live,
                   const Starts& starts, const Members& members);

    const Clearance clearance;
    bool reverse(const PassageOrder& conflict, const Paths& paths) const;
    PriorityCost cost(const Branch& solution, const Transfers& transfers) const;
    bool starts_now(const Passage& point, const Paths& paths) const;
    QueueDecision decision(const PassageOrder& order, const Transfers& transfers) const;

private:
    const PlanningRequest& request_;
    const ReservationTable& live_;
    const Starts& starts_;
    Paths initial_;
    Orders conflicts_;

    PassageKey key(const Passage& point) const;
    PassageRank rank(const Passage& point, const Transfers& transfers) const;
    Milliseconds delay(const Passage& point, const Paths& paths) const;
};

} // namespace traffic_planning_core::coordination
