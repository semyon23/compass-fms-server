#pragma once

#include "coordination/PriorityPolicy.hpp"

namespace traffic_planning_core::coordination {

std::expected<GroupCost, PlanningError> evaluate_cost(const Paths& paths, const Starts& starts);
bool better(const GroupCost& candidate, const GroupCost& current);
bool keep_route(const GroupCost& retained, const GroupCost& best, Milliseconds margin);

// Порог сравнивается с лучшим найденным вариантом один раз, без накопления уступок.
class Selection {
public:
    Selection(const Starts& starts, const PriorityPolicy& policy) : starts_(starts), policy_(policy) {}
    std::expected<void, PlanningError> consider(const Branch& solution);
    bool write(GroupProposal& result, Milliseconds margin) const;

private:
    struct Option {
        Branch branch;
        GroupCost cost;
        PriorityCost priority;
        Transfers transfers;

        bool improves(const std::optional<Option>& previous) const;
    };
    const Starts& starts_;
    const PriorityPolicy& policy_;
    std::set<PassageOrder> immediate_;
    std::optional<Option> best_;
    std::optional<Option> retained_;
};

} // namespace traffic_planning_core::coordination
