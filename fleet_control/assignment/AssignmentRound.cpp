#include "assignment/AssignmentRound.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace assignment {
namespace {
using Action = AssignmentChoice::Action;
using Reason = AssignmentChoice::Reason;

// Только старшая заявка может ждать. Имеет смысл проверять лишь того,
// кто завершит свою поездку прямо в точке её начала.
void add_finishes(const Graph& graph, const Mission& head, const CandidateEvaluator& evaluator,
                  std::span<const FinishingStart> incoming, std::vector<AssignmentOffer>& offers) {
    if (incoming.empty() || !ArrivalWait::eligible(head)) return;
    const auto goal = graph.find_node(head.steps.front().node_id);
    if (!goal) return;
    const auto nodes = graph.arrival_nodes(*goal);
    if (nodes.size() != 1) return;
    for (const auto& peer : incoming) {
        if (!peer.state || peer.start.node != nodes.front()) continue;
        if (auto e = evaluator.evaluate(head, peer.start, Availability::Finishing))
            offers.push_back({head, peer.start, std::move(*e), peer.state});
    }
}
} // namespace

AssignmentPlan plan_assignment(
    const Graph& graph, routing::Router& router, const CandidateEvaluator& evaluator,
    std::span<Mission* const> queue, const ReadyTurns& turns, std::span<const AdmittedStart> idle,
    std::span<const FinishingStart> incoming, ArrivalWait::Time now, std::optional<PendingArrival> previous) {
    if (queue.empty()) return {};
    std::vector<AssignmentOffer> offers;
    offers.reserve(idle.size() + 1);
    for (const auto& [job, start] : idle) {
        if (auto e = evaluator.evaluate(job, start, Availability::Idle))
            offers.push_back({job, start, std::move(*e)});
    }
    const auto idle_count = offers.size();
    add_finishes(graph, *queue.front(), evaluator, incoming, offers);
    auto choice = choose_assignment(graph, router, queue, turns, offers, now, previous);
    if (choice.action == Action::WaitForArrival && choice.wait)
        return {choice.reason, std::move(*choice.wait)};
    // Прогнозные строки не должны попасть в команду назначения.
    if (!choice.selected || *choice.selected >= idle_count) return {choice.reason};

    auto& winner = offers[*choice.selected];
    const auto job = std::ranges::find(queue, &winner.job);
    if (job == queue.end()) return {};
    auto nominal = nominal_cost(graph, router, winner.start.node, winner.job);
    if (!nominal) return {};
    auto& e = winner.evaluation;
    const bool clear = e.approach.edges.empty() || (e.departure &&
        e.departure->result == traffic::PassageOption::Result::Drive && e.arrival_seconds.has_value());
    return {choice.reason, SelectedStart{static_cast<std::size_t>(job - queue.begin()), winner.job.id,
        std::move(winner.start), std::move(e.approach), nominal->seconds, e.arrival_seconds,
        clear, choice.counted_overtake}};
}

std::string_view assignment_reason(Reason reason) {
    switch (reason) {
    case Reason::Ineligible: return "ineligible";
    case Reason::IncompleteSnapshot: return "incomplete_snapshot";
    case Reason::NoIdleCandidate: return "no_idle_candidate";
    case Reason::BlockedDeparture: return "blocked_departure";
    case Reason::QueueOrder: return "queue_order";
    case Reason::UnknownTime: return "unknown_time";
    case Reason::ProtectedTurn: return "protected_turn";
    case Reason::FinishOnSite: return "finish_on_site";
    case Reason::ClearAlternative: return "clear_alternative";
    }
    return "ineligible";
}

} // namespace assignment
