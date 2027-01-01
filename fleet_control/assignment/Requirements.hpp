#pragma once

#include "missions/Mission.hpp"
#include "mission_planning_core/Compatibility.hpp"

#include <map>
#include <span>

namespace fleet_control::planning::requirements {

// Ошибка относится к конкретной станции и, при наличии, её подходу.
struct StationRules {
    mission_planning_core::StationRequirements station;
    std::map<std::string, mission_planning_core::StationRequirements> approaches;
    std::string error;
    std::string error_approach{};
};

using Stations = std::map<std::string, StationRules>;

[[nodiscard]] Stations read_stations(const nlohmann::json& document);

// Проверка ограничений действия до записи новой миссии в каталог.
[[nodiscard]] std::string invalid_field(const nlohmann::json& action);
[[nodiscard]] bool valid_requirements(const nlohmann::json& action);

// Вызывается для проверенной последовательности остановок. Ошибку получает конкретная миссия.
[[nodiscard]] mission_planning_core::MissionRequirements
read_steps(const Mission& job, std::span<const std::vector<std::string>> arrivals, const Stations& stations);

} // namespace fleet_control::planning::requirements
