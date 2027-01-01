#include "planning/robot/RobotAdapter.hpp"

#include "LoadGeometry.hpp"
#include "factsheet.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::robot {
namespace {

namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;
namespace vda = vda5050;

struct InvalidField {
    RobotError code;
    std::string field;
};

void require(bool valid, std::string_view field, RobotError code = RobotError::InvalidCapability) {
    if (!valid) throw InvalidField{code, std::string{field}};
}

bool nonnegative(std::optional<double> value) {
    return !value || (std::isfinite(*value) && *value >= 0.);
}

bool within_limits(std::optional<double> low, std::optional<double> high) {
    return nonnegative(low) && nonnegative(high) && (!low || !high || *low <= *high);
}

void check_source(const RobotIdentity& identity, const vda::Header& header) {
    require(!identity.robot_id.empty() && !identity.manufacturer.empty() && !identity.serial_number.empty() &&
            identity.manufacturer == header.manufacturer && identity.serial_number == header.serial_number,
            "manufacturer/serialNumber", RobotError::WrongRobot);
    require(header.version == vda::kProtocolVersion, "version", RobotError::UnsupportedVersion);
}

vda::Factsheet decode(std::string_view text) {
    const auto json = vda::json::parse(text);
    // Проверяем до приведения к uint32_t, иначе отрицательное или дробное время изменится.
    const vda::json::json_pointer time{"/mobileRobotConfiguration/batteryCharging/minimumChargingTime"};
    if (json.contains(time)) {
        const auto& value = json.at(time);
        require(value.is_number_integer() && value >= 0 && value <= std::numeric_limits<std::uint32_t>::max(),
                "mobileRobotConfiguration.batteryCharging.minimumChargingTime");
    }
    return json.get<vda::Factsheet>();
}

traffic::Polygon mechanical_body(const vda::MobileRobotGeometry& geometry) {
    constexpr auto field = "mobileRobotGeometry.envelopes2d";
    require(geometry.envelopes2d.has_value(), field, RobotError::MissingBody);
    // В паспортах COMPASS и симулятора только mechanical обозначает корпус без груза.
    const vda::Envelope2d* body = nullptr;
    for (const auto& envelope : *geometry.envelopes2d) {
        if (envelope.envelope2d_id != "mechanical") continue;
        require(!body, field, RobotError::InvalidBody);
        body = &envelope;
    }
    require(body, field, RobotError::MissingBody);
    traffic::Polygon contour;
    for (const auto& vertex : body->vertices) {
        require(std::isfinite(vertex.x) && std::isfinite(vertex.y), field, RobotError::InvalidBody);
        contour.push_back({vertex.x, vertex.y});
    }
    if (contour.size() > 1 && contour.front() == contour.back()) contour.pop_back();
    require(contour.size() >= 3, field, RobotError::InvalidBody);
    return contour;
}

traffic::GeometryProfile body_profile(const RobotIdentity& identity, const vda::Factsheet& sheet) {
    const auto& physical = sheet.physical_parameters;
    const auto positive = [](double n) { return std::isfinite(n) && n > 0.; };
    require(positive(physical.length) && positive(physical.width) && positive(physical.maximum_height) &&
            within_limits(physical.minimum_height, physical.maximum_height), "physicalParameters", RobotError::InvalidBody);
    require(positive(physical.maximum_speed) && within_limits(physical.minimum_speed, physical.maximum_speed) &&
            within_limits(physical.minimum_angular_speed, physical.maximum_angular_speed), "physicalParameters.maximumSpeed");

    auto body = mechanical_body(sheet.mobile_robot_geometry);
    const auto [left, right] = std::ranges::minmax_element(body, {}, &traffic::Point::x);
    const auto [bottom, top] = std::ranges::minmax_element(body, {}, &traffic::Point::y);
    constexpr double rounding_m = 1e-9;
    require(right->x - left->x + rounding_m >= physical.length &&
            top->y - bottom->y + rounding_m >= physical.width, "physicalParameters.length/width", RobotError::InvalidBody);

    traffic::GeometryProfile profile;
    profile.id = identity.robot_id + "/" + std::to_string(identity.factsheet_at.time_since_epoch().count());
    if (identity.document_revision) profile.id += "/" + std::to_string(identity.document_revision);
    profile.body.push_back(std::move(body));
    profile.height_m = physical.maximum_height;
    const auto& drive = sheet.type_specification.mobile_robot_kinematics;
    profile.can_rotate_in_place = (drive == vda::mobile_robot_kinematics::kDifferential ||
                                   drive == vda::mobile_robot_kinematics::kOmnidirectional) &&
                                  physical.maximum_angular_speed.value_or(0.) > 0.;
    return profile;
}

mission::ActionScope action_scope(vda::ActionScope scope) {
    switch (scope) {
    case vda::ActionScope::Node: return mission::ActionScope::Node;
    case vda::ActionScope::Edge: return mission::ActionScope::Edge;
    case vda::ActionScope::Instant: return mission::ActionScope::Instant;
    case vda::ActionScope::Zone: return mission::ActionScope::Zone;
    }
    throw InvalidField{RobotError::InvalidCapability, "actionScopes"};
}

std::vector<mission::ActionSignature> action_signatures(const vda::ProtocolFeatures& features) {
    std::vector<mission::ActionSignature> result;
    for (const auto& action : features.mobile_robot_actions) {
        require(!action.action_type.empty() && !action.action_scopes.empty(), "protocolFeatures.mobileRobotActions");
        std::vector<std::string> keys;
        if (action.action_parameters) {
            for (const auto& parameter : *action.action_parameters) {
                require(!parameter.key.empty() && !std::ranges::contains(keys, parameter.key), "actionParameters.key");
                keys.push_back(parameter.key);
            }
        }
        for (const auto scope : action.action_scopes)
            result.push_back({action.action_type, action_scope(scope), keys});
    }
    return result;
}

ChargingLimits charging_limits(const vda::Factsheet& sheet) {
    const auto& config = sheet.mobile_robot_configuration;
    if (!config || !config->battery_charging) return {};
    const auto& battery = *config->battery_charging;
    ChargingLimits result{battery.critical_low_charging_level, battery.minimum_desired_charging_level,
                          battery.maximum_desired_charging_level, {}};
    if (battery.minimum_charging_time) result.minimum_time = std::chrono::seconds{*battery.minimum_charging_time};
    std::optional<double> previous;
    for (const auto level : {result.critical_percent, result.minimum_percent, result.maximum_percent}) {
        if (!level) continue;
        require(within_limits(previous, level) && *level <= 100., "mobileRobotConfiguration.batteryCharging");
        previous = level;
    }
    return result;
}

void check_positions(const std::vector<std::string>& positions) {
    std::set<std::string_view> unique;
    for (const auto& slot : positions)
        require(!slot.empty() && unique.insert(slot).second, "loadSpecification.loadPositions");
}

LoadRule load_rule(const vda::LoadSet& set, const std::vector<std::string>& positions) {
    require(!set.load_type.empty(), "loadSets.loadType");
    require(nonnegative(set.maximum_weight) && nonnegative(set.maximum_speed), "loadSets.maximumWeight/maximumSpeed");
    require(within_limits(set.minimum_loadhandling_height, set.maximum_loadhandling_height) &&
            within_limits(set.minimum_loadhandling_depth, set.maximum_loadhandling_depth), "loadSets.loadhandling");
    LoadRule rule;
    auto& limits = rule.limits;
    limits.load_type = set.load_type;
    if (set.load_positions) {
        check_positions(*set.load_positions);
        for (const auto& slot : *set.load_positions)
            require(std::ranges::contains(positions, slot), "loadSets.loadPositions");
        limits.positions = *set.load_positions;
    }
    limits.max_mass_kg = set.maximum_weight;
    limits.min_height_m = set.minimum_loadhandling_height;
    limits.max_height_m = set.maximum_loadhandling_height;
    limits.min_depth_m = set.minimum_loadhandling_depth;
    limits.max_depth_m = set.maximum_loadhandling_depth;
    if (const auto& size = set.load_dimensions) {
        limits.dimensions = mission::Dimensions{size->length, size->width, size->height};
        require(detail::valid_dimensions(*limits.dimensions), "loadSets.loadDimensions");
    }
    if (const auto& box = set.bounding_box_reference) {
        rule.reference = LoadReference{{box->x, box->y}, box->z, box->theta};
        require(detail::valid_reference(*rule.reference), "loadSets.boundingBoxReference");
    }
    rule.maximum_speed_mps = set.maximum_speed;
    return rule;
}

RobotProfile profile_from(RobotIdentity identity, const vda::Factsheet& sheet) {
    check_source(identity, sheet.header);
    RobotProfile profile;
    profile.identity = std::move(identity);
    profile.geometry = body_profile(profile.identity, sheet);
    profile.maximum_speed_mps = sheet.physical_parameters.maximum_speed;
    profile.charging = charging_limits(sheet);
    profile.robot_class = sheet.type_specification.mobile_robot_class;
    profile.maximum_load_mass_kg = sheet.type_specification.maximum_load_mass;
    require(!profile.robot_class.empty(), "typeSpecification.mobileRobotClass");
    require(nonnegative(profile.maximum_load_mass_kg), "typeSpecification.maximumLoadMass");
    profile.actions = action_signatures(sheet.protocol_features);
    profile.supports_edge_speed = std::ranges::contains(sheet.protocol_features.optional_parameters,
        "order.edges.maximumSpeed", &vda::OptionalParameter::parameter);

    const auto& loads = sheet.load_specification;
    if (loads.load_positions) profile.load_positions = *loads.load_positions;
    check_positions(profile.load_positions);
    if (loads.load_sets) {
        std::set<std::string_view> names;
        for (const auto& set : *loads.load_sets) {
            require(!set.set_name.empty() && names.insert(set.set_name).second, "loadSets.setName");
            profile.load_rules.push_back(load_rule(set, profile.load_positions));
        }
    }
    profile.geometry.possible_loads = detail::possible_loads(profile);
    require(traffic::valid_profile(profile.geometry), "mobileRobotGeometry.envelopes2d", RobotError::InvalidBody);
    return profile;
}

} // namespace

mission::RobotCapabilities RobotProfile::capabilities() const {
    mission::RobotCapabilities result;
    result.robot_class = robot_class;
    result.actions = actions;
    result.load_positions = load_positions;
    result.max_load_mass_kg = maximum_load_mass_kg;
    for (const auto& rule : load_rules) result.load_profiles.push_back(rule.limits);
    return result;
}

std::expected<RobotProfile, RobotIssue> read_profile(RobotIdentity identity, std::string_view factsheet_json) {
    const auto& id = identity.robot_id;
    if (factsheet_json.empty()) return std::unexpected(RobotIssue{RobotError::MissingFactsheet, id, "factsheet"});
    try {
        return profile_from(identity, decode(factsheet_json));
    } catch (const InvalidField& issue) {
        return std::unexpected(RobotIssue{issue.code, id, issue.field});
    } catch (const vda::json::exception&) {
        return std::unexpected(RobotIssue{RobotError::InvalidFactsheet, id, "factsheet"});
    } catch (const std::invalid_argument&) {
        return std::unexpected(RobotIssue{RobotError::InvalidFactsheet, id, "factsheet"});
    }
}

} // namespace fleet_control::planning::robot
