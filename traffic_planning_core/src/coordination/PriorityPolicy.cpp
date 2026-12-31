#include "coordination/PriorityPolicy.hpp"

#include <algorithm>
#include <set>

namespace traffic_planning_core::coordination {

std::strong_ordering PassageRank::operator<=>(const PassageRank& other) const {
    if (protected_turn != other.protected_turn) return protected_turn <=> other.protected_turn;
    // В защищённой очереди новые срочные заявки не должны оттеснять старые.
    if (protected_turn && waiting != other.waiting) return waiting <=> other.waiting;
    if (priority != other.priority) return priority <=> other.priority;
    if (waiting != other.waiting) return waiting <=> other.waiting;
    // При равной очереди предпочтительнее продолжить действующий путь.
    return continuing <=> other.continuing;
}

PriorityPolicy::PriorityPolicy(const PlanningRequest& request, const ReservationTable& live,
                               const Starts& starts, const Members& members)
    : clearance(starts, members), request_(request), live_(live), starts_(starts) {
    for (const auto& id : members) {
        const auto it = starts.find(id);
        if (it != starts.end() && it->second.initial) initial_.emplace(id, it->second.initial);
    }
    conflicts_ = conflicts_on_paths(initial_);
    // У ожидавшего освобождения робота может появиться подход только внутри ветви.
    for (const auto& id : members) {
        const auto it = starts.find(id);
        if (it != starts.end() && !it->second.leaders.empty()) initial_.try_emplace(id, it->second.free);
    }
}

PassageKey PriorityPolicy::key(const Passage& point) const {
    return {starts_.at(point.robot_id).job.movement.request_id, point};
}

bool PriorityPolicy::starts_now(const Passage& point, const Paths& paths) const {
    const auto& route = *paths.at(point.robot_id);
    const auto& schedule = *route.schedule;
    if (point.visit != schedule.start_visit + 1 || !reservation_at(paths, point) ||
        schedule.visits.front().departure != request_.snapshot.now) return false;
    const auto& executions = request_.snapshot.executions;
    const auto execution = std::ranges::find_if(executions, [&](const auto& item) {
        return item.id.robot_id == point.robot_id;
    });
    if (execution != executions.end()) {
        const auto& sample = execution->observation;
        if (!sample || sample->status != MotionStatus::Ready || sample->edge_id ||
            sample->visit != schedule.start_visit || !execution->operations.empty()) return false;
    }
    // Для зачёта нельзя полагаться на прогноз освобождения ещё действующего права.
    for (std::size_t i : {1, 2}) {
        if (live_.blocker(point.robot_id, schedule.reservations[i].space)) return false;
    }
    return true;
}

PassageRank PriorityPolicy::rank(const Passage& point, const Transfers& transfers) const {
    PassageRank value{false, starts_.at(point.robot_id).job.movement.priority};
    value.continuing = live_.robots.at(point.robot_id).route.has_value();
    for (const auto& transfer : transfers) {
        if (transfer.through.robot_id == point.robot_id && point.visit <= transfer.through.visit) {
            value.priority = std::max(value.priority, transfer.priority);
        }
    }
    const auto& queue = request_.state.queue;
    const auto entry = queue.find(key(point));
    if (entry == queue.end() || !starts_now(point, initial_)) return value;
    const auto limit = request_.group_search->max_passes;
    value.protected_turn = limit && entry->second.passed.size() >= *limit;
    value.waiting = request_.snapshot.now - entry->second.since;
    return value;
}

bool PriorityPolicy::reverse(const PassageOrder& conflict, const Paths& paths) const {
    const auto transfers = clearance.evaluate(paths).value_or(Transfers{});
    return rank(conflict.before, transfers) < rank(conflict.after, transfers);
}

Milliseconds PriorityPolicy::delay(const Passage& point, const Paths& paths) const {
    const auto* start = reservation_at(initial_, point);
    const auto* current = reservation_at(paths, point);
    if (start && current) return current->interval->begin - start->interval->begin;
    // При объезде старое прохождение исчезает. Сравниваем прибытие к той же цели.
    const auto arrival = [&](const Paths& options) {
        return options.at(point.robot_id)->schedule->visits.back().arrival;
    };
    return arrival(paths) - arrival(initial_);
}

PriorityCost PriorityPolicy::cost(const Branch& solution, const Transfers& transfers) const {
    // Проверяем также исходные пары. Очередность может следовать из цепочки без прямого ребра PBS.
    std::set<Passage> preferred;
    auto compare = [&](const PassageOrder& pair) {
        const auto a = rank(pair.before, transfers);
        const auto b = rank(pair.after, transfers);
        if (a != b) preferred.insert(a > b ? pair.before : pair.after);
    };
    for (const auto& pair : conflicts_) compare(pair);
    for (const auto& order : solution.orders) {
        if (active(solution.paths, order)) compare(order);
    }
    PriorityCost result;
    for (const auto& point : preferred) {
        const auto loss = delay(point, solution.paths);
        if (loss > Milliseconds{}) result.emplace_back(rank(point, transfers), loss);
    }
    std::ranges::sort(result, std::greater<>{});
    return result;
}

QueueDecision PriorityPolicy::decision(const PassageOrder& order, const Transfers& transfers) const {
    const auto first = rank(order.before, transfers);
    const auto second = rank(order.after, transfers);
    auto reason = QueueReason::GroupCost;
    if (first < second) reason = QueueReason::FeasibleOrder;
    else if (first.protected_turn != second.protected_turn) reason = QueueReason::Protected;
    else if (first.protected_turn && first.waiting != second.waiting) reason = QueueReason::WaitingTime;
    else if (first.priority != second.priority) {
        reason = first.priority > starts_.at(order.before.robot_id).job.movement.priority
            ? QueueReason::Inheritance : QueueReason::Mission;
    } else if (first.waiting != second.waiting) reason = QueueReason::WaitingTime;
    else if (first.continuing != second.continuing) reason = QueueReason::Extension;
    return {key(order.before), key(order.after), reason, starts_now(order.after, initial_)};
}

} // namespace traffic_planning_core::coordination
