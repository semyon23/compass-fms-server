#pragma once

#include "missions/Mission.hpp"

#include <span>
#include <string_view>

namespace mission_loads {

std::string_view load_id(const nlohmann::json& action);
std::string_view pickup_load(const MissionStep& step);
const std::string& drop_source(const MissionStep& step);
bool supplies(const Mission& source, const Mission& pickup, std::size_t step, bool completed);

// Возвращает номер шага, для которого требуется явный afterDropMissionId.
[[nodiscard]] std::optional<std::size_t> link_sources(Mission& mission, std::span<Mission* const> accepted);

} // namespace mission_loads
