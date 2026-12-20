#pragma once

#include "assignment/ReadyAllocation.hpp"

namespace assignment {

// Сравниваем два назначения одного IDLE на одном снимке, до записи в БД.
struct StartForecast {
    const traffic::AssignmentTraffic& snapshot;
    std::span<Mission* const> waiting;
    std::span<const Start> starts;
    const routing::Route& ordinary;   // Путь к первой точке старшей.
    const routing::Route& departure;  // Второй шаг местной заявки.
    const Allocation& normal;
    const Allocation& local;
    std::span<const Costs> costs;
};

enum class ForecastResult { Clear, Following, NoExit, NoApproach, CompetingJob, Slower };

ForecastResult review_start(const Graph& graph, routing::Router& router,
    const traffic::GrantWindow& window, const work_point::DepartureTraffic& state,
    const StartForecast& plan, const std::function<bool(std::string_view, std::uint32_t)>& can_wait);

} // namespace assignment
