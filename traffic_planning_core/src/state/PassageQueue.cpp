#include "state/PassageQueue.hpp"

namespace traffic_planning_core::state {
namespace {

bool valid(const PassageKey& key) {
    return !key.request_id.empty() && !key.passage.robot_id.empty() && !key.passage.element_id.empty();
}

bool admit(PassageQueue& queue, const PlanningResult& result, const PassageReceipt& receipt) {
    // Повтор квитанции не создаёт новую возможность для тех, кто появился позже.
    for (const auto& [key, waiting] : queue) {
        const auto grant = waiting.admitted.find(receipt.passage);
        if (grant != waiting.admitted.end()) return grant->second == receipt.command_id;
        if (waiting.passed.contains(receipt.passage)) return true;
    }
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
            if (!admit(queue, result, receipt)) return invalid;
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
