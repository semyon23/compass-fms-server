#include "fleet/FetchProfile.hpp"

#include "fleet/PlanningInputs.hpp"

namespace fleet_control::planning::robot {

asio::awaitable<std::expected<RobotProfile, RobotIssue>>
fetch_profile(Services& services, fms::database::v1::RobotSpec robot) {
    using Registry = fms::database::v1::RobotRegistry::Stub;
    fms::database::v1::GetFactsheetRequest request;
    fms::database::v1::GetFactsheetResponse response;
    request.set_robot_id(robot.robot_id());
    const auto status = co_await services.call<&Registry::PrepareAsyncGetFactsheet>(
        *services.registry, request, response);
    if (!status.ok()) {
        const auto error = status.error_code() == grpc::StatusCode::NOT_FOUND
            ? RobotError::MissingFactsheet : RobotError::RegistryUnavailable;
        co_return std::unexpected(RobotIssue{error, robot.robot_id(), "GetFactsheet"});
    }
    co_return profile_from_record(robot, response);
}

} // namespace fleet_control::planning::robot
