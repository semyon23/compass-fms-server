#pragma once

#include "coordination/GroupSearch.hpp"
#include "coordination/Passages.hpp"

namespace traffic_planning_core::coordination {

struct StartRoutes {
    Job job;
    Route free{};
    Route initial{};
    Route retained{};
    std::span<const std::string> previous{};
    std::optional<PlanningError> error{};
    bool limited{};
    std::optional<ClearPath> clearance{};
    std::vector<std::string> leaders{};
};

using Starts = std::map<std::string, StartRoutes, std::less<>>;
using Members = std::vector<std::string>;

class IndividualRoutes {
public:
    IndividualRoutes(const PlanningRequest& request, const ReservationTable& live,
                     std::span<const reservations::Estimate> estimates, std::span<const Job> jobs);
    StartRoutes prepare(const Job& job) const;
    void find_departures(Starts& starts) const;
    std::expected<std::vector<Departure>, std::string> dependencies(const Starts& starts, const Paths& paths) const;
    std::expected<Route, PlanningError> replan(const StartRoutes& start, const Branch& branch,
                                               std::optional<std::span<const std::string>> path = {}) const;

private:
    const PlanningRequest& request_;
    ReservationTable fixed_;
    std::span<const reservations::Estimate> estimates_;

    std::expected<Route, PlanningError> route(const Job& job, const ReservationTable& table,
                                              routing::TimedOptions options) const;
    void explain_obstruction(StartRoutes& start) const;
    std::vector<reservations::ForecastExit> departures(const StartRoutes& start, const Paths& paths) const;
};

} // namespace traffic_planning_core::coordination
