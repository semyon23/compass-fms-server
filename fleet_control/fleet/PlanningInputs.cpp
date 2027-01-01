#include "fleet/PlanningInputs.hpp"

#include <google/protobuf/util/time_util.h>

namespace fleet_control::planning::robot {

std::optional<Revision> factsheet_revision(const google::protobuf::Timestamp& stamp) {
    using google::protobuf::util::TimeUtil;
    // Dispatch и таблица robot_factsheets хранят время одного сохранения с точностью до мс.
    if (stamp.seconds() < 0 || stamp.seconds() > TimeUtil::kTimestampMaxSeconds ||
        stamp.nanos() < 0 || stamp.nanos() >= 1'000'000'000 || stamp.nanos() % 1'000'000 != 0) return {};
    return Revision{std::chrono::milliseconds{TimeUtil::TimestampToMilliseconds(stamp)}};
}

namespace {

ObservedLoad observed_load(const fms::v1::Load& source) {
    ObservedLoad load;
    load.cargo.load_id = source.load_id();
    load.cargo.load_type = source.load_type();
    if (source.has_position()) load.cargo.position = source.position();
    if (source.has_weight_kg()) load.cargo.mass_kg = source.weight_kg();
    if (source.has_dimensions()) {
        const auto& size = source.dimensions();
        auto& dimensions = load.cargo.dimensions.emplace();
        dimensions.length_m = size.length_m();
        dimensions.width_m = size.width_m();
        if (size.has_height_m()) dimensions.height_m = size.height_m();
    }
    if (source.has_reference()) {
        const auto& box = source.reference();
        auto& reference = load.reference.emplace();
        reference.center = {box.x_m(), box.y_m()};
        reference.bottom_m = box.z_m();
        if (box.has_theta_rad()) reference.yaw_rad = box.theta_rad();
    }
    return load;
}

} // namespace

std::expected<RobotProfile, RobotIssue>
profile_from_record(const fms::database::v1::RobotSpec& robot,
                    const fms::database::v1::GetFactsheetResponse& record) {
    const auto at = factsheet_revision(record.received_at());
    if (record.registration_id() != robot.registration_id() || !record.has_received_at() || !at)
        return std::unexpected(RobotIssue{RobotError::MissingFactsheet, robot.robot_id(), "received_at"});
    return read_profile({robot.robot_id(), robot.manufacturer(), robot.serial_number(), *at, record.revision()},
                        record.factsheet_json());
}

std::expected<RobotObservation, RobotIssue>
observation_from_status(const fms::v1::RobotStatus& status) {
    const auto at = factsheet_revision(status.factsheet_received_at());
    if (!status.has_factsheet_received_at() || !at)
        return std::unexpected(RobotIssue{RobotError::MissingFactsheet, status.robot_id(), "factsheet_received_at"});
    RobotObservation observation{status.robot_id(), *at, {}, {}, status.factsheet_revision()};
    if (status.has_pose() && status.localized()) observation.heading_rad = status.pose().theta();
    if (status.loads_observed()) {
        auto& loads = observation.loads.emplace();
        for (const auto& load : status.loads()) loads.push_back(observed_load(load));
    } else if (status.loads_size() != 0) {
        // От предыдущей версии Dispatch могли прийти только ID и тип, без геометрии.
        return std::unexpected(RobotIssue{RobotError::InvalidLoad, status.robot_id(), "loads_observed"});
    }
    return observation;
}

std::expected<RobotInputs, RobotIssue>
inputs_from_status(const RobotProfile& profile, const fms::v1::RobotStatus& status) {
    auto observation = observation_from_status(status);
    if (!observation) return std::unexpected(observation.error());
    return prepare_robot(profile, *observation);
}

} // namespace fleet_control::planning::robot
