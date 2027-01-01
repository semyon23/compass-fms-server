#pragma once

#include "planning/service/Frame.hpp"

namespace fleet_control::planning::service {

struct Space {
    traffic_planning_core::ReservationSpace stop;
    std::vector<traffic_planning_core::ReservationSpace> exits;
};

using Claims = std::map<std::string, Space>;

[[nodiscard]] bool fits(const Space& place, const Claims& claims);
[[nodiscard]] bool overlaps_stop(const Space& place, const traffic_planning_core::ReservationSpace& actual);
[[nodiscard]] bool available(const Space& place, const std::string& robot,
                              const traffic_planning_core::PlanningState& state);
// Восстанавливаем геометрию уже занятого места без выдачи нового разрешения.
[[nodiscard]] std::optional<Space> reserved_space(const Frame& frame, const std::string& id,
                                                  const std::string& station, const std::string& arrival);
[[nodiscard]] std::optional<Space> inspect(const Frame& frame, const std::string& id,
                                           const std::string& station, const std::string& arrival,
                                           const Claims& claims);

} // namespace fleet_control::planning::service
