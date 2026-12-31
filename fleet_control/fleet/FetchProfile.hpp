#pragma once

#include "planning/robot/RobotAdapter.hpp"
#include "services/Services.hpp"

namespace fleet_control::planning::robot {

// Регистрационная запись принадлежит корутине до ответа Database.
[[nodiscard]] asio::awaitable<std::expected<RobotProfile, RobotIssue>>
fetch_profile(Services& services, fms::database::v1::RobotSpec robot);

} // namespace fleet_control::planning::robot
