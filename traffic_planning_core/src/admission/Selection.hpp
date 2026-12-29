#pragma once

#include "admission/Candidates.hpp"
#include "reservations/Protection.hpp"

namespace traffic_planning_core::admission {

struct Review {
    const PlanningRequest& input;
    const PlanningResult& trial;
    std::span<const reservations::Estimate> estimates;
    const ReservationTable& live;
};

// При отказе уменьшаем предел одного пути. Повторный расчёт потока выполняет planning.
bool verify(const Review& review, Candidates& batch);
std::vector<RobotPlan> decisions(Candidates batch, Milliseconds now);

} // namespace traffic_planning_core::admission
