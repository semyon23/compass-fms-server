#include "fleet/PlanningInputs.hpp"
#include "planning/tests/RobotFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <google/protobuf/util/time_util.h>

namespace fleet_control::planning::robot::test {
namespace {

struct RegistryData {
    fms::database::v1::RobotSpec spec;
    fms::database::v1::GetFactsheetResponse record;
    fms::v1::RobotStatus status;

    RegistryData() {
        spec.set_robot_id(identity.robot_id);
        spec.set_serial_number(identity.serial_number);
        spec.set_manufacturer(identity.manufacturer);
        record.set_factsheet_json(vda5050::json(passport()).dump());
        *record.mutable_received_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(
            identity.factsheet_at.time_since_epoch().count());
        status.set_robot_id(identity.robot_id);
        *status.mutable_factsheet_received_at() = record.received_at();
        status.mutable_pose()->set_theta(0.6);
        status.set_localized(true);
        status.set_loads_observed(true);
    }
};

TEST_CASE("Two passports saved at the same millisecond still require matching revisions") {
    RegistryData data;
    data.record.set_revision(2);
    const auto profile = profile_from_record(data.spec, data.record);
    REQUIRE(profile.has_value());
    data.status.set_factsheet_revision(1);
    const auto old = inputs_from_status(*profile, data.status);
    REQUIRE_FALSE(old.has_value());
    CHECK(old.error().code == RobotError::StaleFactsheet);
    data.status.set_factsheet_revision(2);
    CHECK(inputs_from_status(*profile, data.status).has_value());
}

TEST_CASE("A registry document and serialized Dispatch observation supply the same robot to both planners") {
    RegistryData data;
    const auto profile = profile_from_record(data.spec, data.record);
    REQUIRE(profile.has_value());
    auto* load = data.status.add_loads();
    load->set_load_id("pallet");
    load->set_load_type("EPAL");
    load->set_position("front");
    load->set_weight_kg(0.);
    load->mutable_dimensions()->set_length_m(1.);
    load->mutable_dimensions()->set_width_m(0.6);
    load->mutable_reference()->set_x_m(-0.2);
    load->mutable_reference()->set_y_m(0.1);
    load->mutable_reference()->set_z_m(0.3);
    load->mutable_reference()->set_theta_rad(0.);
    fms::v1::RobotStatus received;
    REQUIRE(received.ParseFromString(data.status.SerializeAsString()));
    const auto inputs = inputs_from_status(*profile, received);
    REQUIRE(inputs.has_value());
    REQUIRE(inputs->assignment.has_value());
    CHECK(inputs->motion.robot_id == inputs->assignment->robot_id);
    REQUIRE(inputs->assignment->current_loads.size() == 1);
    const auto& cargo = inputs->assignment->current_loads.front();
    CHECK(cargo.load_id == "pallet");
    CHECK(cargo.load_type == "EPAL");
    CHECK(cargo.mass_kg == 0.);
    CHECK(cargo.position == "front");
    CHECK(cargo.dimensions == mission_planning_core::Dimensions{1., 0.6});
    const auto& geometry = *inputs->motion.geometry;
    CHECK(geometry.heading_rad == 0.6);
    REQUIRE(geometry.loads->size() == 1);
    const auto& footprint = geometry.loads->front();
    CHECK(footprint.placement == traffic_planning_core::Pose{{-0.2, 0.1}, 0.});
    CHECK_FALSE(footprint.top_height_m.has_value());
}

TEST_CASE("Control accepts only the passport revision announced by Dispatch") {
    RegistryData data;
    const auto profile = profile_from_record(data.spec, data.record).value();
    auto error = RobotError::MissingFactsheet;
    SECTION("no timestamp") { data.status.clear_factsheet_received_at(); }
    SECTION("newer status") {
        data.status.mutable_factsheet_received_at()->set_seconds(13);
        error = RobotError::StaleFactsheet;
    }
    SECTION("other robot") {
        data.status.set_robot_id("R11");
        error = RobotError::WrongRobot;
    }
    SECTION("unversioned database response") {
        data.record.clear_received_at();
        const auto result = profile_from_record(data.spec, data.record);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().code == RobotError::MissingFactsheet);
        return;
    }
    const auto result = inputs_from_status(profile, data.status);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == error);
}

TEST_CASE("A legacy or unlocalized status cannot confirm a free slot or heading") {
    RegistryData data;
    const auto profile = profile_from_record(data.spec, data.record).value();
    data.status.set_localized(false);
    data.status.clear_loads_observed();
    const auto unknown = inputs_from_status(profile, data.status);
    REQUIRE(unknown.has_value());
    CHECK_FALSE(unknown->motion.geometry->heading_rad.has_value());
    CHECK_FALSE(unknown->motion.geometry->loads.has_value());
    CHECK_FALSE(unknown->assignment.has_value());

    data.status.add_loads()->set_load_id("legacy");
    const auto incomplete = inputs_from_status(profile, data.status);
    REQUIRE_FALSE(incomplete.has_value());
    CHECK(incomplete.error().code == RobotError::InvalidLoad);
}

} // namespace
} // namespace fleet_control::planning::robot::test
