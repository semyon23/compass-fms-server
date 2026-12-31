#pragma once

#include "planning/robot/RobotAdapter.hpp"
#include "factsheet.hpp"

#include <chrono>
#include <string>
#include <vector>

namespace fleet_control::planning::robot::test {

inline const RobotIdentity identity{"R6", "COMPASS", "106", Revision{std::chrono::milliseconds{12345}}};

inline vda5050::Factsheet passport() {
    namespace vda = vda5050;
    vda::Factsheet sheet;
    sheet.header.manufacturer = identity.manufacturer;
    sheet.header.serial_number = identity.serial_number;
    sheet.header.timestamp = "2026-12-31T12:00:00Z";
    auto& type = sheet.type_specification;
    type.series_name = "Carrier";
    type.mobile_robot_class = "CARRIER";
    type.mobile_robot_kinematics = "DIFFERENTIAL";
    type.maximum_load_mass = 1000.;
    auto& physical = sheet.physical_parameters;
    physical.length = 0.8;
    physical.width = 0.6;
    physical.maximum_height = 0.5;
    physical.maximum_speed = 1.5;
    physical.maximum_angular_speed = 1.2;
    auto& envelopes = sheet.mobile_robot_geometry.envelopes2d.emplace();
    envelopes.push_back({"scanner", {{-2., -2.}, {2., -2.}, {0., 2.}}, {}});
    envelopes.push_back({"mechanical", {{-0.5,-0.3}, {0.3,-0.3}, {0.3,0.3}, {-0.5,0.3}}, {}});
    auto& features = sheet.protocol_features;
    features.optional_parameters.push_back({"order.edges.maximumSpeed", vda::Support::Supported, {}});
    auto& action = features.mobile_robot_actions.emplace_back();
    action.action_type = "pick";
    action.action_scopes = {vda::ActionScope::Node, vda::ActionScope::Instant};
    action.action_parameters.emplace().push_back({"lhd", vda::ValueDataType::String, {}, true});

    auto& loads = sheet.load_specification;
    loads.load_positions = std::vector<std::string>{"front"};
    auto& rule = loads.load_sets.emplace().emplace_back();
    rule.set_name = "DEFAULT";
    rule.load_type = "EPAL";
    rule.load_dimensions = vda::LoadDimensions{1.2, 0.8, 1.};
    rule.bounding_box_reference = vda::BoundingBoxReference{-0.15, 0., 0.2, 0.};
    rule.minimum_loadhandling_height = 0.1;
    rule.maximum_loadhandling_height = 0.8;
    rule.minimum_loadhandling_depth = 0.2;
    rule.maximum_loadhandling_depth = 0.6;
    rule.maximum_speed = 0.5;
    auto& battery = sheet.mobile_robot_configuration.emplace().battery_charging.emplace();
    battery.critical_low_charging_level = 10.;
    battery.minimum_desired_charging_level = 30.;
    battery.maximum_desired_charging_level = 90.;
    return sheet;
}

inline auto parse(const vda5050::Factsheet& sheet) {
    return read_profile(identity, vda5050::json(sheet).dump());
}

inline RobotObservation unloaded() {
    return {identity.robot_id, identity.factsheet_at, 0., std::vector<ObservedLoad>{}};
}

inline RobotObservation loaded() {
    auto state = unloaded();
    state.loads->push_back({{"1", "EPAL", 900., {}, "front"}, {}});
    return state;
}

} // namespace fleet_control::planning::robot::test
