#pragma once

#include "fleet_database.pb.h"
#include "planning/robot/RobotAdapter.hpp"

namespace fleet_control::planning::robot {

[[nodiscard]] std::optional<Revision> factsheet_revision(const google::protobuf::Timestamp& stamp);

[[nodiscard]] std::expected<RobotProfile, RobotIssue>
profile_from_record(const fms::database::v1::RobotSpec& robot,
                    const fms::database::v1::GetFactsheetResponse& record);

[[nodiscard]] std::expected<RobotObservation, RobotIssue>
observation_from_status(const fms::v1::RobotStatus& status);

[[nodiscard]] std::expected<RobotInputs, RobotIssue>
inputs_from_status(const RobotProfile& profile, const fms::v1::RobotStatus& status);

} // namespace fleet_control::planning::robot
