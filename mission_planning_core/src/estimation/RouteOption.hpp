#pragma once

#include "mission_planning_core/PairEstimate.hpp"

namespace mission_planning_core::estimation {

// В расчёт допускаем проверенный подход или известную нижнюю границу времени.
struct RouteOption {
    Candidate candidate;
    std::variant<ApproachCost, ApproachLowerBound> estimate;

    [[nodiscard]] ApproachCost best_case() const {
        if (const auto* cost = std::get_if<ApproachCost>(&estimate)) return *cost;
        // Пробег ещё неизвестен. Его нижняя граница нужна для сравнения при равном времени.
        return {std::get<ApproachLowerBound>(estimate).time, 0.0};
    }
};

} // namespace mission_planning_core::estimation
