#pragma once

#include "coordination/IndividualRoutes.hpp"

namespace traffic_planning_core::coordination {

std::expected<GroupCost, PlanningError> evaluate_cost(const Paths& paths, const Starts& starts);
bool better(const GroupCost& candidate, const GroupCost& current);
bool keep_route(const GroupCost& retained, const GroupCost& best, Milliseconds margin);

// Порог сравнивается с лучшим найденным вариантом один раз, без накопления уступок.
class Selection {
public:
    explicit Selection(const Starts& starts) : starts_(starts) {}
    std::expected<void, PlanningError> consider(const Branch& solution);
    bool write(GroupProposal& result, Milliseconds margin) const;

private:
    struct Option {
        Branch branch;
        GroupCost cost;
    };
    const Starts& starts_;
    std::optional<Option> best_;
    std::optional<Option> retained_;
};

} // namespace traffic_planning_core::coordination
