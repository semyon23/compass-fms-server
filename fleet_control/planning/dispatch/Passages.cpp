#include "planning/dispatch/Commands.hpp"

#include <algorithm>
#include <set>

namespace fleet_control::planning::dispatch {
namespace {

namespace traffic = traffic_planning_core;

// Подтверждение заказа не считается проездом. Берём только принятые ядром наблюдения.
bool passed(const traffic::PlanningState& prior, const traffic::PlanningResult& result,
            const traffic::PassageKey& key, const std::string& command) {
    const auto& id = key.passage.robot_id;
    const auto history = prior.commands.find(id);
    if (history == prior.commands.end() || !history->second.ids.contains(command) ||
        !history->second.latest || history->second.latest->feedback.receipt.request_id != key.request_id)
        return false;
    const auto robot = prior.reservations.robots.find(id);
    if (robot == prior.reservations.robots.end() || !robot->second.route ||
        robot->second.route->base_end < key.passage.visit) return false;
    const auto motion = std::ranges::find_if(result.motion, [&](const auto& report) {
        return report.execution.same_step(history->second.execution);
    });
    return motion != result.motion.end() && motion->issue == traffic::MotionIssue::None && motion->accepted &&
           motion->accepted->execution == motion->execution && motion->accepted->visit >= key.passage.visit;
}

} // namespace

traffic::ExecutionFeedback unissued(const traffic::PlanningResult& result, const traffic::PlanningState& prior) {
    traffic::ExecutionFeedback feedback{result.source, traffic::ApplicationStatus::Applied};
    std::set<traffic::PassageKey> seen;
    for (const auto& [waiting, entry] : prior.queue) {
        for (const auto& [key, command] : entry.admitted) {
            if (seen.insert(key).second && passed(prior, result, key, command))
                feedback.passages.push_back({key, command, traffic::PassageOutcome::Used});
        }
    }
    if (result.plans.empty()) return feedback;
    auto& commands = feedback.commands.emplace();
    for (const auto& plan : result.plans) {
        if (!plan.required.empty()) commands.emplace(plan.robot_id, traffic::CommandReceipt{});
    }
    return feedback;
}

void admit_passages(traffic::ExecutionFeedback& feedback, const traffic::PlanningResult& result) {
    if (!feedback.commands) return;
    std::set<traffic::PassageKey> seen;
    for (const auto& receipt : feedback.passages) seen.insert(receipt.passage);
    for (const auto& group : result.proposals) {
        if (group.failure) continue;
        for (const auto& choice : group.queue) {
            const auto& key = choice.first;
            if (!choice.ready || !choice.countable || !seen.insert(key).second) continue;
            const auto& id = key.passage.robot_id;
            const auto issued = feedback.commands->find(id);
            if (issued == feedback.commands->end() || issued->second.outcome != traffic::CommandOutcome::Installed)
                continue;
            const auto plan = std::ranges::find(result.plans, id, &traffic::RobotPlan::robot_id);
            if (plan != result.plans.end() && plan->covers(key))
                feedback.passages.push_back({key, issued->second.command_id, traffic::PassageOutcome::Admitted});
        }
    }
}

} // namespace fleet_control::planning::dispatch
