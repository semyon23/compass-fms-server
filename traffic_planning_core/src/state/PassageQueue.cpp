#include "state/PassageQueue.hpp"

#include <algorithm>

namespace traffic_planning_core {

bool RobotPlan::covers(const PassageKey& key) const {
    const auto& passage = key.passage;
    if (robot_id != passage.robot_id || request_id != key.request_id || passage.visit <= previous_end ||
        passage.visit > base_end || base_end > edges.size()) return false;
    if (passage.on_lane) return edges[passage.visit - 1] == passage.element_id;
    const auto offset = passage.visit - previous_end;
    if (offset > required.size() / 2) return false;
    const auto& node = required[2 * offset - 1];
    return std::ranges::find(node.resources, ResourceUse{NodeUse{passage.element_id}}) != node.resources.end();
}

} // namespace traffic_planning_core

namespace traffic_planning_core::state {
namespace {

bool valid(const PassageKey& key) {
    return !key.request_id.empty() && !key.passage.robot_id.empty() && !key.passage.element_id.empty();
}

bool covers(const PlanningResult& result, const CommandBatch& batch, const PassageReceipt& event) {
    const auto& passage = event.passage.passage;
    const auto command = batch.find(passage.robot_id);
    if (command == batch.end() || command->second.command_id != event.command_id ||
        command->second.outcome == CommandOutcome::Rejected || command->second.outcome == CommandOutcome::NotIssued) {
        return false;
    }
    const auto plan = std::ranges::find(result.plans, passage.robot_id, &RobotPlan::robot_id);
    return plan != result.plans.end() && plan->covers(event.passage);
}

bool admit(PassageQueue& queue, const PlanningResult& result, const PassageReceipt& receipt,
           const std::optional<CommandBatch>& commands) {
    // Повтор квитанции не создаёт новую возможность для тех, кто появился позже.
    for (const auto& [key, waiting] : queue) {
        const auto grant = waiting.admitted.find(receipt.passage);
        if (grant != waiting.admitted.end()) return grant->second == receipt.command_id;
        if (waiting.passed.contains(receipt.passage)) return true;
    }
    if (commands && !covers(result, *commands, receipt)) return false;
    bool matched = false;
    for (const auto& group : result.proposals) {
        if (group.failure) continue;
        for (const auto& choice : group.queue) {
            if (!choice.countable || !choice.ready || choice.first != receipt.passage) continue;
            auto& waiting = queue.at(choice.waiting);
            waiting.admitted.emplace(choice.first, receipt.command_id);
            matched = true;
        }
    }
    return matched;
}

void remove_refusals(PassageQueue& queue, const ReservationTable& live) {
    for (auto& [key, waiting] : queue) {
        std::erase_if(waiting.admitted, [&](const auto& grant) {
            const auto& [passage, command] = grant;
            const auto robot = live.robots.find(passage.passage.robot_id);
            if (robot == live.robots.end() || !robot->second.route ||
                robot->second.route->rejected_command != command) return false;
            if (waiting.ahead == passage) waiting.ahead.reset();
            return true;
        });
    }
}

void reconcile(PassageQueue& queue, const PassageReceipt& receipt) {
    for (auto& [key, waiting] : queue) {
        const auto grant = waiting.admitted.find(receipt.passage);
        if (grant == waiting.admitted.end() || grant->second != receipt.command_id) continue;
        if (receipt.outcome == PassageOutcome::Used) waiting.passed.insert(receipt.passage);
        waiting.admitted.erase(grant);
        if (waiting.ahead == receipt.passage) waiting.ahead.reset();
    }
}

} // namespace

std::expected<void, PlanningError> update_queue(PassageQueue& queue, const PlanningResult& result,
                                               const ExecutionFeedback& feedback) {
    const auto invalid = std::unexpected(PlanningError::FeedbackMismatch);
    remove_refusals(queue, result.reservations);
    for (const auto& group : result.proposals) {
        if (group.failure) continue;
        for (const auto& choice : group.queue) {
            if (!choice.ready) continue;
            if (!valid(choice.waiting) || !valid(choice.first) ||
                choice.waiting.passage.robot_id == choice.first.passage.robot_id) return invalid;
            auto& entry = queue.try_emplace(choice.waiting, QueueEntry{result.now}).first->second;
            if (entry.since > result.now) return invalid;
            entry.ahead = choice.first;
        }
    }
    std::set<PassageKey> seen;
    for (const auto& receipt : feedback.passages) {
        if (!valid(receipt.passage) || receipt.command_id.empty() || !seen.insert(receipt.passage).second) {
            return invalid;
        }
        switch (receipt.outcome) {
        case PassageOutcome::Admitted:
            if (!admit(queue, result, receipt, feedback.commands)) return invalid;
            break;
        case PassageOutcome::Used:
        case PassageOutcome::Rejected:
            reconcile(queue, receipt);
            break;
        default: return invalid;
        }
    }
    for (const auto& key : feedback.finished) {
        if (!valid(key)) return invalid;
        queue.erase(key);
        for (auto& [other, waiting] : queue) {
            waiting.admitted.erase(key);
            if (waiting.ahead == key) waiting.ahead.reset();
        }
    }
    return {};
}

} // namespace traffic_planning_core::state
