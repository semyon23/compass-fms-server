#include "assignment/AssignmentChoice.hpp"
#include "fms_types.pb.h"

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

// При закрытом подъезде сохраняем прежнее правило старта на месте.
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

// После освобождения нужен известный путь к той же точке.
// Время последнего ребра уже входит в срок ожидания.
std::optional<ApproachCost> nearby_approach(const AssignmentOffer& peer, const AssignmentOffer& idle,
                                            double limit_metres) {
    const auto& e = peer.evaluation;
    if (&peer.job != &idle.job || !peer.state || peer.start.robot == idle.start.robot ||
        e.availability != Availability::LastEdge || !e.arrival_seconds || e.departure ||
        !std::isfinite(*e.arrival_seconds) || !std::isfinite(e.approach.seconds) ||
        e.approach.seconds <= 0 || e.approach.edges.empty() ||
        e.approach.nodes.size() != e.approach.edges.size() + 1 ||
        e.approach.nodes.front() != peer.start.node ||
        e.approach.nodes.back() != idle.evaluation.approach.nodes.back() ||
        !std::isfinite(e.empty_metres) || e.empty_metres < 0 || e.empty_metres >= limit_metres) return {};
    return ApproachCost{e.approach.seconds, e.empty_metres};
}

// Сравниваем с доступным выездом. Время с последнего State не доказывает
// движение робота и не уменьшает оценку последнего ребра.
std::optional<ArrivalWait> wait_for_nearby(const Graph& graph, routing::Router& router,
    const AssignmentOffer& idle, Offers offers, ArrivalWait::Time now, std::optional<PendingArrival> previous) {
    const auto& job = idle.job;
    if (idle.evaluation.approach.edges.empty()) return {};
    if (previous && (&previous->job != &job || !previous->wait.after_release || !previous->state))
        return {};
    const auto direct = nominal_cost(graph, router, idle.start.node, job);
    if (!direct || direct->local) return {};
    // Если сосед продлил base, время выезда свободного робота может
    // стать неизвестным. Проверяем выигрыш даже для свободной карты.
    const auto seconds = std::min(direct->seconds, idle.evaluation.arrival_seconds.value_or(infinity));
    const auto metres = std::min(direct->metres, idle.evaluation.empty_metres);

    // У финиша State может опередить закрытие прежнего заказа.
    // Сохраняем только штатный срок сверки, без нового прогноза.
    if (previous && !previous->state->driving()) {
        auto wait = previous->wait;
        // Если робот уже допущен к выбору, решает текущий маршрут.
        // Доезд по старому прогнозу больше не влияет на выбор исполнителя.
        const bool released = std::ranges::any_of(offers, [&](const auto& offer) {
            return &offer.job == &job && offer.start.robot == wait.robot &&
                   offer.evaluation.availability == Availability::Idle;
        });
        if (!released && wait.after_release->metres < metres &&
            wait.review(graph, *previous->state, false, seconds, now)) return wait;
        return {};
    }

    std::optional<ArrivalWait> best;
    const auto rank = [now](const ArrivalWait& wait) {
        const auto left = std::chrono::duration<double>(wait.deadline - now).count();
        return std::tuple{left + wait.after_release->seconds, wait.after_release->metres,
                          std::string_view(wait.robot)};
    };
    for (const auto& peer : offers) {
        const auto travel = nearby_approach(peer, idle, metres);
        if (!travel) continue;
        if (previous) {
            if (previous->wait.robot != peer.start.robot) continue;
            auto wait = previous->wait;
            wait.after_release = travel;
            if (wait.review(graph, *previous->state, true, seconds, now)) return wait;
            return {};
        }
        auto wait = ArrivalWait::begin(graph, router, job, peer.start, *peer.state, seconds, now, travel);
        if (wait && wait->review(graph, *peer.state, true, seconds, now) &&
            (!best || rank(*wait) < rank(*best))) best = std::move(wait);
    }
    return best;
}

} // namespace

std::span<Mission* const> automatic_cohort(std::span<Mission* const> queue) {
    auto jobs = ready_pair_cohort(queue);
    // Не переносим обгон через ручную заявку, действие или зависимость.
    const auto end = std::ranges::find_if(jobs, [](const Mission* job) { return !comparable_move(*job); });
    return jobs.first(end - jobs.begin());
}

bool may_wait_nearby(std::span<Mission* const> queue) {
    if (queue.empty() || !ArrivalWait::eligible(*queue.front())) return false;
    return std::ranges::none_of(queue.subspan(1), [&](const Mission* other) {
        return other->map_id == queue.front()->map_id;
    });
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
    if (!turns.protected_job(head)) {
        const auto& idle = offers[first.index];
        // Начинаем сравнение только при открытом выезде. Если выезд закрылся,
        // проверяем прежний прогноз без переноса срока и без смены робота.
        const bool reviewing = previous && previous->wait.after_release;
        if ((first.clear || reviewing) && may_wait_nearby(queue)) {
            auto wait = wait_for_nearby(graph, router, idle, offers, now, previous);
            if (wait) return {Action::WaitForArrival, Reason::FinishNearby, {}, std::move(wait)};
        } else if (!first.clear && !reviewing) {
            auto wait = wait_for_arrival(graph, router, idle, offers, now, previous);
            if (wait) return {Action::WaitForArrival, Reason::FinishOnSite, {}, std::move(wait)};
        }
    }
    if (!first.allowed) return {Action::Recheck, Reason::BlockedDeparture};
    // Неизвестное время подхода сохраняем и после выбора исполнителя.
    if (!first.seconds) return {Action::StartHead, Reason::UnknownTime, first.index};
    const auto reason = first.clear && turns.protected_job(head) ? Reason::ProtectedTurn : Reason::QueueOrder;
    return {Action::StartHead, reason, first.index};
}

} // namespace assignment
