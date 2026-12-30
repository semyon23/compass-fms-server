#include "AssignmentPolicy.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>

namespace mission_planning_core::assignment {
namespace {

using Cost = AssignmentPolicy::Cost;

int common_exponent(std::span<const estimation::RouteOption> routes) {
    int smallest = std::numeric_limits<double>::max_exponent;
    for (const auto& route : routes) {
        const double meters = route.best_case().empty_distance_m;
        if (meters == 0) continue;
        int exponent;
        std::frexp(meters, &exponent);
        smallest = std::min(smallest, exponent);
    }
    return smallest;
}

// Сравниваем суммы переданных double точно, включая разность на обратных дугах.
Cost distance_units(double meters, int common) {
    if (meters == 0) return 0;
    int exponent;
    const auto fraction = std::frexp(meters, &exponent);
    const Cost mantissa{std::ldexp(fraction, std::numeric_limits<double>::digits)};
    return mantissa << (exponent - common);
}

Cost rank_unit(std::span<const estimation::RouteOption> routes, const Cost& time_unit, std::size_t limit) {
    const auto longest = std::ranges::max_element(routes, {}, [](const auto& route) {
        return route.best_case().time;
    });
    return time_unit * (Cost{longest->best_case().time.count()} * limit + 1);
}

} // namespace

AssignmentPolicy::AssignmentPolicy(std::span<const QueueEntry> queue, std::size_t resource_count,
                                   std::span<const estimation::RouteOption> routes)
    : distance_exponent_(common_exponent(routes)), mission_costs_(queue.size()), resource_units_(queue.size()) {
    // От младших разрядов к старшим — ID робота или места, выбранные заявки, метры, время, ранги.
    // Каждый следующий разряд превосходит весь возможный разброс младших в группе.
    Cost resource_space = 1;
    for (auto& unit : resource_units_ | std::views::reverse) {
        unit = resource_space;
        resource_space *= resource_count;
    }
    distance_unit_ = resource_space << queue.size();
    const auto farthest = std::ranges::max_element(routes, {}, [](const auto& route) {
        return route.best_case().empty_distance_m;
    });
    const auto limit = std::min(queue.size(), resource_count);
    const Cost distance_bound = distance_units(farthest->best_case().empty_distance_m, distance_exponent_) * limit;
    time_unit_ = (distance_bound + 1) * distance_unit_;

    // За каждый ранг считаем число назначений. Индекс внутри ранга решает только полное равенство.
    Cost rank_reward = rank_unit(routes, time_unit_, limit);
    Cost tie_reward = resource_space;
    for (auto remaining = queue.size(); remaining > 0; --remaining) {
        const auto i = remaining - 1;
        mission_costs_[i] = rank_reward + tie_reward;
        if (i > 0 && queue[i - 1].rank != queue[i].rank) rank_reward *= limit + 1;
        tie_reward *= 2;
    }
    // Поток максимальной величины можно получить, сохранив уже выбранные заявки.
    // При фиксированном числе назначений вычитание наград из общей константы сохраняет выбор.
    const Cost highest = mission_costs_.front();
    for (auto& cost : mission_costs_) cost = highest - cost;
}

const AssignmentPolicy::Cost& AssignmentPolicy::mission_cost(std::size_t mission) const {
    return mission_costs_[mission];
}

AssignmentPolicy::Cost AssignmentPolicy::route_cost(std::size_t mission, std::size_t resource,
                                                     const ApproachCost& route) const {
    const auto distance = distance_units(route.empty_distance_m, distance_exponent_);
    return route.time.count() * time_unit_ + distance * distance_unit_ + resource * resource_units_[mission];
}

} // namespace mission_planning_core::assignment
