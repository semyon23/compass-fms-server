#pragma once

#include "coordination/Passages.hpp"

namespace traffic_planning_core::coordination {

// Один выбор PBS. Границы пересчитываются по фактическим путям текущей ветви.
struct Maneuver {
    PassageOrder crossing; // Последний контакт ведущего с исходным спорным проездом.
    Orders clearances; // Для попутного движения каждый проезд открывается по мере освобождения.
};

Maneuver detect_maneuver(const Paths& paths, const PassageOrder& conflict);
Orders maneuver_clearances(const Branch& branch);
std::vector<reservations::PassageLimit> limits_for(const TransportNetwork& graph,
                                                   const Branch& branch, const std::string& robot,
                                                   bool fixed_path);

} // namespace traffic_planning_core::coordination
