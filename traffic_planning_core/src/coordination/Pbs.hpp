#pragma once

#include "coordination/PriorityPolicy.hpp"

#include <functional>

namespace traffic_planning_core::coordination {

using NewDependency = std::function<std::optional<std::string>(const std::string&, const RouteEstimate&)>;

struct BranchChecks {
    NewDependency outside;
    const CheckDepartures& departures;
};

// При обнаружении внешней связи сравнение продолжается в расширенной группе.
std::optional<std::string> solve(GroupProposal& group, const Starts& starts, const IndividualRoutes& routes,
                                 const GroupSearchOptions& options, const PriorityPolicy& policy,
                                 const BranchChecks& checks);

} // namespace traffic_planning_core::coordination
