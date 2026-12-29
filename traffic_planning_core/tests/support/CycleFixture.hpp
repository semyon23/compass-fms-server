#pragma once

#include "AdmissionFixture.hpp"

namespace traffic_planning_core::test {

inline CommandReceipt receipt_for(const RobotPlan& plan, CommandOutcome outcome, std::string command = "cmd") {
    if (outcome == CommandOutcome::NotIssued) return {};
    return {outcome, std::move(command), plan.execution, plan.request_id,
            {plan.edges.begin(), plan.edges.begin() + plan.base_end}};
}

inline ExecutionFeedback responses(const PlanningResult& result, CommandOutcome outcome = CommandOutcome::Accepted) {
    ExecutionFeedback feedback{result.source, ApplicationStatus::Applied, {}, {}, CommandBatch{}};
    for (const auto& plan : result.plans) {
        if (!plan.required.empty()) feedback.commands->emplace(plan.robot_id, receipt_for(plan, outcome));
    }
    return feedback;
}

inline auto apply_to(const MotionFixture& fleet, const PlanningResult& result, const ExecutionFeedback& feedback) {
    return fleet.planner.apply_feedback(fleet.state, result, feedback);
}

inline void complete(MotionFixture& fleet, const PlanningResult& result, const ExecutionFeedback& feedback) {
    fleet.state = apply_to(fleet, result, feedback).value();
    ++fleet.snapshot.id.sequence;
}

inline void complete(MotionFixture& fleet, const PlanningResult& result, CommandOutcome outcome) {
    complete(fleet, result, responses(result, outcome));
}

} // namespace traffic_planning_core::test
