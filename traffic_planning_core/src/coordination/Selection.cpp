#include "coordination/Selection.hpp"

#include <algorithm>
#include <cmath>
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

std::expected<void, PlanningError> Selection::consider(const Branch& solution) {
    const auto cost = evaluate_cost(solution.paths, starts_);
    if (!cost) return std::unexpected(cost.error());
    if (!best_ || better(*cost, best_->cost)) best_ = Option{solution, *cost};
    const bool preserves_routes = std::ranges::all_of(solution.paths, [&](const auto& pair) {
        const auto& prior = starts_.at(pair.first).retained;
        return !prior || pair.second->edges == prior->edges;
    });
    if (preserves_routes && (!retained_ || better(*cost, retained_->cost))) {
        retained_ = Option{solution, *cost};
    }
    return {};
}

bool Selection::write(GroupProposal& result, Milliseconds margin) const {
    if (!best_) return false;
    const auto& chosen = retained_ && keep_route(retained_->cost, best_->cost, margin) ? *retained_ : *best_;
    result.cost = chosen.cost;
    for (const auto& [id, route] : chosen.branch.paths) {
        const auto& start = starts_.at(id);
        result.routes.emplace(id, CoordinatedRoute{start.job.movement.request_id, *route,
                                                   *start.free->travel_time, loss(*route, *start.free)});
    }
    for (const auto& order : chosen.branch.orders) {
        if (active(chosen.branch.paths, order)) result.order.push_back(order);
    }
    return true;
}

} // namespace traffic_planning_core::coordination
