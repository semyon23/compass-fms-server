#pragma once

#include "routing/Sipp.hpp"

#include <memory>

namespace traffic_planning_core::coordination {

using Route = std::shared_ptr<const RouteEstimate>;
using Paths = std::map<std::string, Route, std::less<>>;
using Orders = std::vector<PassageOrder>;

struct Branch {
    Paths paths;
    Orders orders{};
};

// Возвращает спорную пару, порядок ещё не выбран.
std::optional<PassageOrder> first_conflict(const Paths& paths);
Orders conflicts_on_paths(const Paths& paths);
const PlannedReservation* reservation_at(const Paths& paths, const Passage& point);
bool active(const Paths& paths, const PassageOrder& order);
bool satisfied(const Paths& paths, const PassageOrder& order);
bool cyclic(const Branch& branch);
std::vector<reservations::PassageLimit> limits_for(const TransportNetwork& graph,
                                                   const Branch& branch, const std::string& robot);

} // namespace traffic_planning_core::coordination
