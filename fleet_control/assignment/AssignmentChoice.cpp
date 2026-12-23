#include "assignment/AssignmentChoice.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>
#include <tuple>
#include <utility>

namespace assignment {
namespace {
using Action = AssignmentChoice::Action;
using Reason = AssignmentChoice::Reason;
using Result = traffic::PassageOption::Result;
using Offers = std::span<const AssignmentOffer>;
constexpr double infinity = std::numeric_limits<double>::infinity();

struct IdleChoice {
    std::size_t index;
    std::optional<double> seconds;
    bool clear;
    bool allowed = true;
};

// Заявка с неизвестным сроком остаётся запасным вариантом для старшей.
// Нельзя выиграть обгон, если для этого сосед потеряет уже доступный выезд.
std::optional<IdleChoice> idle_choice(const AssignmentOffer& offer, std::size_t index) {
    const auto& e = offer.evaluation;
    if (e.availability != Availability::Idle || offer.start.robot.empty() ||
        e.approach.nodes.empty() || e.approach.nodes.front() != offer.start.node ||
        !std::isfinite(e.empty_metres) || e.empty_metres < 0 ||
        (e.arrival_seconds && (!std::isfinite(*e.arrival_seconds) || *e.arrival_seconds < 0))) return {};
    if (e.approach.edges.empty()) {
        if (e.approach.nodes.size() != 1 || e.arrival_seconds != 0. || e.departure) return {};
        return IdleChoice{index, 0., true};
    }
    if (!e.departure || e.approach.edges.size() + 1 != e.approach.nodes.size()) return {};
    const auto result = e.departure->result;
    // Отказ в выезде закрывает только эту пару. Сохраняем старшую в сравнении,
    // чтобы очередь могла проверить другой независимый старт.
    if (!e.departure->delayed.empty() || result == Result::NoStop ||
        result == Result::PriorGrant || result == Result::LostExit || result == Result::Deadline)
        return IdleChoice{index, {}, false, false};
    if (result == Result::UnknownExit) return IdleChoice{index, {}, false};
    if (result != Result::Drive && result != Result::Approach && result != Result::Wait) return {};
    return IdleChoice{index, e.arrival_seconds, result == Result::Drive && e.arrival_seconds.has_value()};
}

// Равные оценки не должны зависеть от порядка обхода парка.
std::optional<IdleChoice> best_idle(const Mission& job, Offers offers, double limit, bool clear_only) {
    std::optional<IdleChoice> best;
    const auto rank = [&](const IdleChoice& choice) {
        const auto& offer = offers[choice.index];
        return std::tuple{!choice.allowed, choice.seconds.value_or(infinity), offer.evaluation.empty_metres,
                          std::string_view(offer.start.robot)};
    };
    for (std::size_t i = 0; i < offers.size(); ++i) {
        if (&offers[i].job != &job) continue;
        const auto item = idle_choice(offers[i], i);
        if (!item || (clear_only && !item->clear)) continue;
        if (item->seconds ? *item->seconds >= limit : limit != infinity) continue;
        if (!best || rank(*item) < rank(*best)) best = item;
    }
    return best;
}

// Путь может быть свободен до цели, но без безопасной первой остановки.
// Тогда независимая заявка может уехать. Старшая сохраняет право на следующий ход.
bool open_without_stop(const Mission& head, Offers offers) {
    return std::ranges::any_of(offers, [&](const auto& offer) {
        const auto& e = offer.evaluation;
        return &offer.job == &head && e.availability == Availability::Idle && e.departure &&
               e.departure->result == Result::NoStop && !e.approach.edges.empty() &&
               e.departure->clear == e.approach.edges.size();
    });
}

// Только начало на месте после подтверждённого завершения. Прогноз поездки
// занятого робота по новому пути не является основанием задержать заявку.
bool finishes_here(const AssignmentOffer& incoming, const AssignmentOffer& idle) {
    const auto& e = incoming.evaluation;
    const auto& start = incoming.start;
    const auto& goals = idle.evaluation.same_goal;
    const auto peer = goals.find(start.robot);
    return &incoming.job == &idle.job && start.robot != idle.start.robot && incoming.state &&
           e.availability == Availability::Finishing && !e.departure && e.empty_metres == 0 &&
           e.approach.edges.empty() && e.approach.nodes.size() == 1 &&
           e.approach.nodes.front() == start.node && start.node == idle.evaluation.approach.nodes.back() &&
           e.arrival_seconds == start.edge_seconds && peer != goals.end() &&
           peer->second == traffic::PassageClaim::Base;
}

std::optional<ArrivalWait> wait_for_arrival(const Graph& graph, routing::Router& router,
    const AssignmentOffer& idle, Offers offers, ArrivalWait::Time now, std::optional<PendingArrival> previous) {
    const auto& job = idle.job;
    if (!ArrivalWait::eligible(job)) return {};
    // Сравниваем с кратчайшим временем подхода. Неизвестный простой не даёт
    // права увеличить срок ожидания до произвольной величины.
    const auto approach = nominal_cost(graph, router, idle.start.node, job);
    if (!approach || approach->local) return {};
    if (previous) {
        if (&previous->job != &job || !previous->state) return {};
        auto wait = previous->wait;
        const bool confirmed = std::ranges::any_of(offers, [&](const auto& peer) {
            return peer.start.robot == wait.robot && finishes_here(peer, idle);
        });
        // Если State опередил MoveProgress, сохраняем штатный срок синхронизации.
        if (wait.review(graph, *previous->state, confirmed, approach->seconds, now)) return wait;
        return {};
    }
    for (const auto& peer : offers) {
        if (!finishes_here(peer, idle)) continue;
        auto wait = ArrivalWait::begin(graph, router, job, peer.start, *peer.state, approach->seconds, now);
        if (wait && wait->review(graph, *peer.state, true, approach->seconds, now)) return wait;
    }
    return {};
}

} // namespace

std::span<Mission* const> automatic_cohort(std::span<Mission* const> queue) {
    auto jobs = ready_pair_cohort(queue);
    // Не переносим обгон через ручную заявку, действие или зависимость.
    const auto end = std::ranges::find_if(jobs, [](const Mission* job) { return !comparable_move(*job); });
    return jobs.first(end - jobs.begin());
}

AssignmentChoice choose_assignment(const Graph& graph, routing::Router& router,
    std::span<Mission* const> queue, const ReadyTurns& turns, Offers offers,
    ArrivalWait::Time now, std::optional<PendingArrival> previous) {
    if (queue.empty() || queue.front()->map_id != graph.map_id) return {};
    const auto jobs = automatic_cohort(queue);
    if (jobs.empty()) return {};

    const auto& head = *jobs.front();
    const auto evaluate = [&](const Mission& job, double limit, bool clear_only) {
        // Младшая заявка может отвлечь свободного робота только на открытый путь.
        return best_idle(job, offers, limit, clear_only || &job != &head);
    };
    const auto choice = select_ready_mission(jobs, turns, evaluate);
    if (!choice.candidate) return {Action::Recheck, Reason::NoIdleCandidate};
    if (choice.offset)
        return {Action::StartOther, Reason::ClearAlternative, choice.candidate->index, {},
                choice.counted_overtake || open_without_stop(head, offers)};

    const auto& first = *choice.candidate;
    if (!first.clear && !turns.protected_job(head)) {
        auto wait = wait_for_arrival(graph, router, offers[first.index], offers, now, previous);
        if (wait) return {Action::WaitForArrival, Reason::FinishOnSite, {}, std::move(wait)};
    }
    if (!first.allowed) return {Action::Recheck, Reason::BlockedDeparture};
    // Неизвестное время подхода сохраняем и после выбора исполнителя.
    if (!first.seconds) return {Action::StartHead, Reason::UnknownTime, first.index};
    const auto reason = first.clear && turns.protected_job(head) ? Reason::ProtectedTurn : Reason::QueueOrder;
    return {Action::StartHead, reason, first.index};
}

} // namespace assignment
