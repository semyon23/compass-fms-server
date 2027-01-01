#include "planning/assignment/Assignment.hpp"

#include <algorithm>

namespace fleet_control::planning::assignment {

std::string Step::id() const {
    return "s" + std::to_string(index);
}

std::string Step::order(const std::string& mission) const {
    auto result = mission + "-" + id();
    if (attempt > 1) result += "-a" + std::to_string(attempt);
    return result;
}

std::optional<mission_planning_core::Candidate> Binding::destination() const {
    const auto& stops = mission.requirements.steps;
    if (!step.attempt || step.index >= stops.size()) return {};
    auto pair = assignment.candidate;
    if (pair.mission_id != mission.mission_id || pair.target_id != stops.front().target_id) return {};
    const auto& stop = stops[step.index];
    if (step.index) {
        pair.target_id = stop.target_id;
        pair.arrival_node_id = step.arrival;
    } else if (!step.arrival.empty() && step.arrival != pair.arrival_node_id) return {};
    if (!std::ranges::contains(stop.arrivals, pair.arrival_node_id, &mission_planning_core::Arrival::node_id))
        return {};
    return pair;
}

bool Binding::matches(const snapshots::ConfirmedMove& move) const {
    const auto& id = move.issued.id;
    return move.mission_id == mission.mission_id && id.robot_id == assignment.candidate.robot_id &&
           move.attempt == step.attempt && id.step_id == step.id() && id.order_id == step.order(mission.mission_id);
}

bool Binding::follows(const Binding& prior, const snapshots::ConfirmedMove& before,
                      const snapshots::ConfirmedMove& after) const {
    if (source != prior.source || assignment.candidate != prior.assignment.candidate ||
        mission.queued_at != prior.mission.queued_at || waiting_allowance != prior.waiting_allowance ||
        !prior.matches(before) || !matches(after) || !destination() ||
        before.issued.command_pending || before.issued.pending_extension || before.issued.rejected_extension_id ||
        after.issued.command_pending || after.issued.pending_extension || after.issued.rejected_extension_id ||
        after.confirmed_visit || after.order_update || after.confirmed_node != after.issued.origin) return false;

    const auto& path = before.issued;
    const auto& next = after.issued;
    if (step.index == prior.step.index) {
        return step.attempt > prior.step.attempt && step.attempt - prior.step.attempt == 1 &&
               !before.confirmed_visit && next.origin == path.origin && next.edges == path.edges &&
               next.id.revision == path.id.revision && next.base_end == path.base_end &&
               next.issued_speed_limits_mps == path.issued_speed_limits_mps && next.station_visits == path.station_visits;
    }
    const auto goal = prior.destination();
    return step.index == prior.step.index + 1 && step.attempt == 1 && goal &&
           path.base_end == path.edges.size() && next.origin == goal->arrival_node_id &&
           !next.base_end && !next.id.revision && (next.edges.empty() || after.waiting_for_release);
}

} // namespace fleet_control::planning::assignment
