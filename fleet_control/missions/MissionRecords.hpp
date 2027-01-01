#pragma once

#include "missions/MissionCatalog.hpp"
#include "fleet_database.pb.h"

namespace mission_records {

[[nodiscard]] fms::database::v1::SaveMissionRequest create(const Mission& mission, const std::string& instance = {});
[[nodiscard]] fms::database::v1::SaveMissionRequest save(const MissionCatalog::Write& write, const std::string& instance = {});
[[nodiscard]] Mission decode(const fms::database::v1::MissionRecord& record);
[[nodiscard]] MissionCatalog restore(const fms::database::v1::ListActiveMissionsResponse& response);

} // namespace mission_records
