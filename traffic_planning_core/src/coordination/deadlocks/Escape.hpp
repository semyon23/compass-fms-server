#pragma once

#include "coordination/deadlocks/Resolution.hpp"
#include "coordination/flow/Review.hpp"
#include "coordination/flow/Traffic.hpp"

namespace traffic_planning_core::deadlocks {

class EscapeSearch {
public:
    EscapeSearch(const flow::Traffic& traffic, const PlanningResult& result, const CheckMoves& check);
    void require_clear_exit(const std::vector<std::string>& members, flow::Manoeuvres& exits) const;
    WaitCycle resolve(const std::vector<std::string>& members);

private:
    using Path = std::vector<std::string>;
    const flow::Traffic& traffic_;
    const PlanningResult& result_;
    const CheckMoves& check_;
    std::vector<ExecutionState> chosen_;
    std::map<std::string, std::size_t> spent_;

    bool clears(const WaitCycle& cycle, const std::string& id, const ReservationSpace& stop) const;
    bool clears_at(const WaitCycle& cycle, const flow::Participant& robot, std::size_t visit) const;
    bool can_continue(WaitCycle& cycle) const;
    bool check_path(WaitCycle& cycle, const flow::Participant& robot, const Path& edges);
    void search(WaitCycle& cycle, std::size_t budget);
    std::size_t remaining(const std::vector<std::string>& members) const;
};

} // namespace traffic_planning_core::deadlocks
