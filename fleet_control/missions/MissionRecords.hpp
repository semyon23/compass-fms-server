#pragma once

#include "missions/MissionCatalog.hpp"
#include "fleet_database.pb.h"

namespace mission_records {

[[nodiscard]] fms::database::v1::SaveMissionRequest create(const Mission& mission);
[[nodiscard]] fms::database::v1::SaveMissionRequest save(const MissionCatalog::Write& write);
[[nodiscard]] Mission decode(const fms::database::v1::MissionRecord& record);
[[nodiscard]] MissionCatalog restore(const fms::database::v1::ListActiveMissionsResponse& response);

} // namespace mission_records
