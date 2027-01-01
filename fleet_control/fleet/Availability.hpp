#ifndef FLEETMANAGERSYSTEM_AVAILABILITY_HPP
#define FLEETMANAGERSYSTEM_AVAILABILITY_HPP
#pragma once

#include "fleet_database.pb.h"
#include "maps/MapLocation.hpp"
#include <string>

struct Graph;

inline constexpr double kOnNodeTolerance = 0.5; // metres

[[nodiscard]] bool stopped_at(const fms::v1::RobotStatus& status, const MapPosition& point);

// Только для оставшихся вызовов прежнего MissionRunner.
[[nodiscard]] bool stopped_on_node(const fms::v1::RobotStatus& status, const Graph& graph, const std::string& node);

// Может ли робот брать работу и почему нет — контракт UI, раздел 5.1. Чистая функция: тот же вход — тот же ответ.
// status == nullptr — от робота ещё ничего не было.
// low_battery_percent — ниже этого заряда незаряжающийся робот не готов (LOW_BATTERY).
// DELETING и потерю связи с dispatch учитывает AvailabilityTracker: в статусе робота этого нет.
[[nodiscard]] fms::database::v1::RobotAvailability
availability_of(const fms::v1::RobotStatus* status, double low_battery_percent, const MapLocation& position);

#endif //FLEETMANAGERSYSTEM_AVAILABILITY_HPP
