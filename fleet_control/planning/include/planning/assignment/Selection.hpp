#pragma once

#include "planning/assignment/Assignment.hpp"

namespace fleet_control::planning::assignment {

// Варианты служебной поездки используют те же оценки и окно, что и назначение работы.
using Choices = std::variant<mission_planning_core::AssignmentSnapshot, mission_planning_core::SlotSnapshot>;

[[nodiscard]] Selection select(const std::shared_ptr<const MapCalculation>& source, const Choices& choices,
                               const traffic_planning_core::RoutingWindow& window,
                               const mission_planning_core::PlanningOptions& options, Progress& progress);

} // namespace fleet_control::planning::assignment
