#pragma once

#include "fleet/CommandJournal.hpp"
#include "missions/Mission.hpp"

#include <nlohmann/json.hpp>

namespace fleet_control::planning::dispatch::journal {

// Нумерацию прежнего Control определяет порядок элементов именно в сохранённой карте.
struct LegacyLayout {
    traffic_planning_core::EnvironmentId environment;
    std::vector<std::string> nodes;
    std::vector<std::string> edges;
    snapshots::Milliseconds waiting_allowance;
    std::optional<double> tolerance_m{};
};

[[nodiscard]] std::optional<LegacyLayout>
legacy_layout(const traffic_planning_core::EnvironmentId& id, const nlohmann::json& document,
              snapshots::Milliseconds window, std::optional<double> tolerance_m = {});

// Изменяется только копия метаданных. Запросы, номера попыток и command_id сохраняются.
[[nodiscard]] bool normalize_legacy(std::vector<fms::database::v1::StoredControlCommand>& records,
                                    const Mission& job, const traffic_planning_core::PlanningEnvironment& environment,
                                    const LegacyLayout* layout);

} // namespace fleet_control::planning::dispatch::journal
