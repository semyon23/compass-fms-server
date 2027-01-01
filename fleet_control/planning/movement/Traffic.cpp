#include "planning/MapPlanningContext.hpp"

#include <format>

namespace fleet_control::planning {

std::optional<double> movement::remaining_base(const traffic_planning_core::MotionAssessment& assessment,
                                                const traffic_planning_core::ExecutionState& issued) {
    if (assessment.execution != issued.id || !assessment.accepted || assessment.accepted->execution != issued.id)
        return {};
    if (assessment.base_review) return assessment.base_review->remaining_m;
    for (const auto& visit : assessment.visits)
        if (visit.visit == issued.base_end) return visit.distance_m;
    return {};
}

const movement::WaitRecord* MapPlanningContext::traffic_wait(const std::string& id) const {
    const auto robot = robots_.find(id);
    if (robot == robots_.end() || recovering(id) || !robot->second.diagnostics.wait) return nullptr;
    return &*robot->second.diagnostics.wait;
}

std::string movement::wait_id(const std::string& registration, const std::string& mission,
                              std::size_t step, const WaitRecord& wait) {
    return std::format("{}/{}/{}/{}", registration, mission, step, wait.since.count());
}

const char* movement::wait_reason(traffic_planning_core::WaitReason value) {
    using enum traffic_planning_core::WaitReason;
    switch (value) {
    case Occupied: return "OCCUPIED";
    case Committed: return "COMMITTED";
    case Pending: return "PENDING";
    case RequiredExit: return "REQUIRED_EXIT";
    case Section: return "SECTION";
    case Spacing: return "SPACING";
    }
    return "UNKNOWN";
}

const char* movement::wait_code(const WaitRecord& wait) {
    if (wait.opposing) return "OPPOSITE_DIRECTION";
    return wait.reasons.empty() ? "TRAFFIC" : wait_reason(*wait.reasons.begin());
}

void MapPlanningContext::record_review(const traffic_planning_core::SnapshotId& source,
                                       std::optional<metrics::Duration> elapsed,
                                       const std::shared_ptr<const movement::Review>& proposals,
                                       const MapResult<>& applied) {
    auto result = metrics::Completion::Applied;
    if (!applied) {
        const auto* cause = std::get_if<MapFailure>(&applied.error().reason);
        result = cause && *cause == MapFailure::OutdatedResult ? metrics::Completion::Outdated : metrics::Completion::Failed;
    }
    auto* cycle = timeline_.finish(source, result, elapsed);
    if (!cycle || !proposals) return;
    cycle->describe(*proposals);
    if (!applied) return;
    for (auto& [id, row] : cycle->robots) {
        const auto* seen = observation(id);
        if (!row.sample && seen) row.sample = seen->state.stamp;
        if (const auto* wait = traffic_wait(id)) row.wait = *wait;
    }
}

void MapPlanningContext::remember_traffic() {
    const auto& result = movements_->result();
    std::map<std::string, const traffic_planning_core::MotionAssessment*> assessments;
    for (const auto& motion : result.motion) assessments.emplace(motion.execution.robot_id, &motion);
    for (const auto& plan : result.plans) {
        const auto found = robots_.find(plan.robot_id);
        if (found == robots_.end() || !found->second.binding ||
            found->second.binding->mission.mission_id != plan.request_id ||
            !result.base_checks.contains(plan.robot_id)) continue;
        movement::ReviewRecord review{result.now, {}, plan.decision};
        if (const auto it = assessments.find(plan.robot_id); it != assessments.end())
            review.base = it->second->base_review;
        found->second.diagnostics.review = review;
    }

    movement::Status status;
    collect_waits(*movements_, status);
    std::map<std::string, std::set<traffic_planning_core::WaitReason>> reasons;
    for (const auto& blocked : status.blocked) reasons[blocked.robot].insert(blocked.reason);
    for (auto& [id, robot] : robots_) {
        auto& wait = robot.diagnostics.wait;
        const auto found = reasons.find(id);
        if (found == reasons.end()) {
            wait.reset();
            continue;
        }
        if (!wait) wait = movement::WaitRecord{robot.wait.since().value_or(result.now), result.now, {}};
        const auto limit = result.flow.limits.find(id);
        const bool opposing = limit != result.flow.limits.end() &&
                              limit->second.reason == traffic_planning_core::FlowReason::Opposing;
        if (wait->reasons != found->second || wait->opposing != opposing) {
            wait->opposing = opposing;
            wait->reason_since = result.now;
            wait->reasons = std::move(found->second);
        }
    }
}

movement::TrafficFrame MapPlanningContext::traffic_frame() const {
    movement::TrafficFrame frame;
    frame.environment = environment_;
    frame.state = state_;
    frame.status = movement_status();
    if (frame.status.source) frame.review = movement_review();
    frame.complete = inputs_available_ && !inventory_missing_ && !replacement_ && recoveries_.empty() &&
                     state_->unreconciled.empty() && state_->connection_losses.empty() &&
                     (frame.review || (robots_.empty() && !running_ && state_->reservations.robots.empty()));
    for (const auto& [id, recovery] : recoveries_) {
        frame.recovering.insert(id);
        frame.interruptions.emplace(id, recovery.ticket);
    }
    for (const auto& [id, robot] : robots_) {
        if (robot.expired || !robot.verified || recovering(id)) {
            frame.complete = false;
            frame.recovering.insert(id);
        }
        if (const auto& seen = robot.history.latest()) frame.samples.emplace(id, seen->state.stamp);
        if (!robot.binding || recovering(id)) continue;
        const auto& binding = *robot.binding;
        auto& journey = frame.journeys[id];
        journey.mission = binding.mission.mission_id;
        journey.step = binding.visit_index();
        journey.attempt = binding.step.attempt;
        journey.assignment = binding.source;
        if (auto destination = binding.destination()) journey.arrival = destination->arrival_node_id;
        if (robot.move && binding.matches(*robot.move) && robot.move->issued.id.environment == environment_->id)
            journey.confirmed = robot.move;
        if (robot.pending) {
            journey.pending = robot.pending->ticket;
            journey.unknown = robot.pending->unknown;
        }
        journey.history = robot.diagnostics;
    }
    return frame;
}

} // namespace fleet_control::planning
