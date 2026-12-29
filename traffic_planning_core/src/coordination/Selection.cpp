#include "coordination/Selection.hpp"

#include <algorithm>
#include <cmath>
#include <ranges>
#include <tuple>

namespace traffic_planning_core::coordination {
namespace {

Milliseconds loss(const RouteEstimate& route, const RouteEstimate& free) {
    // Одинаковая граница выезда. Ожидание уже входит во время прибытия.
    const auto arrival = route.schedule->visits.back().arrival;
    const auto baseline = free.schedule->visits.back().arrival;
    return std::max(Milliseconds{}, arrival - baseline);
}

bool add(Milliseconds& sum, Milliseconds value) {
    if (value > Milliseconds::max() - sum) return false;
    sum += value;
    return true;
}

ScheduleAlternative summary(const Paths& paths, const GroupCost& cost) {
    ScheduleAlternative result{cost, {}};
    for (const auto& [id, route] : paths) {
        result.routes.emplace(id, RouteAlternative{route->edges, route->length_m, route->schedule->waiting});
    }
    return result;
}

} // namespace

std::expected<GroupCost, PlanningError> evaluate_cost(const Paths& paths, const Starts& starts) {
    GroupCost cost;
    for (const auto& [id, route] : paths) {
        const auto& start = starts.at(id);
        const auto delay = loss(*route, *start.free);
        cost.extra_distance_m += std::max(0., route->length_m - start.free->length_m);
        cost.penalty_seconds += route->penalty_seconds;
        if (!add(cost.total_loss, delay) || !add(cost.waiting, route->schedule->waiting) ||
            !std::isfinite(cost.extra_distance_m) || !std::isfinite(cost.penalty_seconds)) {
            return std::unexpected(PlanningError::RouteOutOfRange);
        }
        cost.worst_loss = std::max(cost.worst_loss, delay);
        if (!start.previous.empty() && !std::ranges::equal(route->edges, start.previous)) ++cost.changed_routes;
    }
    return cost;
}

bool better(const GroupCost& candidate, const GroupCost& current) {
    const auto rank = [](const GroupCost& c) {
        return std::tie(c.total_loss, c.worst_loss, c.penalty_seconds, c.extra_distance_m, c.changed_routes);
    };
    return rank(candidate) < rank(current);
}

bool keep_route(const GroupCost& retained, const GroupCost& best, Milliseconds margin) {
    return retained.total_loss - best.total_loss <= margin;
}

bool Selection::Option::improves(const std::optional<Option>& previous) const {
    if (!previous) return true;
    if (priority != previous->priority) return priority < previous->priority;
    // Цена отложенной заявки неизвестна. Её отсутствие нельзя засчитывать как нулевую потерю.
    if (branch.paths.size() != previous->branch.paths.size()) return branch.paths.size() > previous->branch.paths.size();
    return better(cost, previous->cost);
}

bool Selection::at_lower_bound(std::size_t participants) const {
    return best_ && best_->branch.paths.size() == participants && best_->priority.empty() &&
           best_->cost == GroupCost{} && best_->branch.orders.empty();
}

std::expected<void, PlanningError> Selection::consider(const Branch& solution) {
    const auto transfers = policy_.clearance.evaluate(solution.paths);
    if (!transfers) return std::unexpected(PlanningError::RouteBlocked);
    const auto cost = evaluate_cost(solution.paths, starts_);
    if (!cost) return std::unexpected(cost.error());
    for (const auto& order : solution.orders) {
        if (active(solution.paths, order) && policy_.starts_now(order.before, solution.paths)) {
            immediate_.insert(order);
        }
    }
    Option candidate{solution, *cost, policy_.cost(solution, *transfers), *transfers};
    if (record_alternatives_) considered_.push_back(summary(solution.paths, *cost));
    if (candidate.improves(best_)) best_ = candidate;
    const bool preserves_routes = std::ranges::all_of(solution.paths, [&](const auto& pair) {
        const auto& prior = starts_.at(pair.first).retained;
        return !prior || pair.second->edges == prior->edges;
    });
    if (preserves_routes && candidate.improves(retained_)) retained_ = std::move(candidate);
    return {};
}

void Selection::write_routes(GroupProposal& result, const Paths& paths) const {
    for (const auto& [id, route] : paths) {
        const auto& start = starts_.at(id);
        result.routes.emplace(id, CoordinatedRoute{start.job.movement.request_id, *route,
                                                   *start.free->travel_time, loss(*route, *start.free)});
    }
}

bool Selection::write(GroupProposal& result, Milliseconds margin) const {
    if (!best_) return false;
    const bool keep = retained_ && retained_->priority == best_->priority &&
                      retained_->branch.paths.size() == best_->branch.paths.size() &&
                      keep_route(retained_->cost, best_->cost, margin);
    const auto& chosen = keep ? *retained_ : *best_;
    result.transfers = chosen.transfers;
    result.cost = chosen.cost;
    write_routes(result, chosen.branch.paths);
    if (record_alternatives_) {
        const auto selected = summary(chosen.branch.paths, chosen.cost);
        for (const auto& option : considered_) {
            if (!std::ranges::equal(option.routes | std::views::keys, selected.routes | std::views::keys)) continue;
            if (option == selected) continue;
            if (std::ranges::find(result.alternatives, option) == result.alternatives.end()) {
                result.alternatives.push_back(option);
            }
        }
    }
    for (const auto& order : chosen.branch.orders) {
        if (!active(chosen.branch.paths, order)) continue;
        result.order.push_back(order);
        auto decision = policy_.decision(order, chosen.transfers);
        decision.countable = decision.ready && policy_.starts_now(order.before, chosen.branch.paths) &&
                             immediate_.contains({order.after, order.before});
        result.queue.push_back(std::move(decision));
    }
    return true;
}

} // namespace traffic_planning_core::coordination
