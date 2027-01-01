#pragma once

#include "missions/Mission.hpp"
#include "mission_planning_core/Compatibility.hpp"

#include <map>
#include <span>

namespace fleet_control::planning::requirements {

// Данные редактора отделены от сети движения. Ошибка одной станции не блокирует остальные.
struct StationRules {
    mission_planning_core::StationRequirements station;
    std::map<std::string, mission_planning_core::StationRequirements> approaches;
    std::string error;
};

using Stations = std::map<std::string, StationRules>;

[[nodiscard]] Stations read_stations(const nlohmann::json& document);

// Проверка ограничений действия до записи новой миссии в каталог.
[[nodiscard]] bool valid_requirements(const nlohmann::json& action);

// Вызывается для проверенной последовательности остановок. Ошибку получает конкретная миссия.
[[nodiscard]] mission_planning_core::MissionRequirements
read_steps(const Mission& job, std::span<const std::vector<std::string>> arrivals, const Stations& stations);

} // namespace fleet_control::planning::requirements
