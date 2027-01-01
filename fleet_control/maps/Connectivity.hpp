#pragma once

#include <string>
#include <vector>

struct DraftMap;
namespace traffic_planning_core { struct TransportNetwork; }

namespace fleet_control::planning::environment {

[[nodiscard]] std::vector<std::string> connectivity_warnings(const traffic_planning_core::TransportNetwork& network);
// Редактор разрешает сохранить черновик без полной модели станции. Только для предупреждений UI.
[[nodiscard]] std::vector<std::string> draft_warnings(const DraftMap& graph);

} // namespace fleet_control::planning::environment
