#pragma once

#include "fleet_database.pb.h"

#include <string>
#include <utility>

namespace robot_map {

inline std::string conflict(const fms::database::v1::RobotSpec& robot, const std::string& map) {
    if (robot.assigned_map_id().empty()) return "MAP_NOT_ASSIGNED";
    if (robot.assigned_map_id() != map) return "MAP_MISMATCH";
    return {};
}

inline bool busy(const fms::v1::RobotStatus& status) {
    return status.driving() || !status.mission_id().empty();
}

// Изменение имени и меток не обновляет assigned_at. Повтор старого State не открывает допуск.
inline bool after_assignment(const fms::database::v1::RobotSpec& spec, const fms::v1::RobotStatus& status) {
    const auto& state = status.last_state_at();
    const auto& assignment = spec.assigned_at();
    return status.registration_id() == spec.registration_id() && status.has_last_state_at() &&
           std::pair{state.seconds(), state.nanos()} > std::pair{assignment.seconds(), assignment.nanos()};
}

inline std::string restriction(const fms::database::v1::RobotSpec& robot, const fms::v1::RobotStatus* status) {
    if (robot.assigned_map_id().empty()) return "MAP_NOT_ASSIGNED";
    if (!status || !status->has_pose() || status->pose().map_id().empty()) return {};
    if (auto issue = conflict(robot, status->pose().map_id()); !issue.empty()) return issue;
    if (!after_assignment(robot, *status)) return "WAITING_FOR_STATE";
    return {};
}

} // namespace robot_map
