#include "LoadGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

namespace fleet_control::planning::robot {
namespace {

namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;

bool applies_to(const LoadRule& rule, const std::string& slot) {
    return rule.limits.positions.empty() || std::ranges::contains(rule.limits.positions, slot);
}

bool matches(const LoadRule& rule, const mission::Load& load) {
    return (load.load_type.empty() || load.load_type == rule.limits.load_type) &&
           (!load.position || applies_to(rule, *load.position));
}

traffic::LoadFootprint footprint(const mission::Dimensions& size, const LoadReference& reference) {
    double x = size.length_m / 2.;
    double y = size.width_m / 2.;
    // Если угол неизвестен, покрываем любой поворот прямоугольника вокруг центра.
    if (!reference.yaw_rad) x = y = std::hypot(x, y);
    traffic::LoadFootprint result;
    result.contour = {{-x, -y}, {x, -y}, {x, y}, {-x, y}};
    result.placement = {reference.center, reference.yaw_rad.value_or(0.)};
    if (size.height_m) result.top_height_m = reference.bottom_m + *size.height_m;
    return result;
}

void restrict_speed(traffic::RobotState& robot, const LoadRule& rule) {
    const auto limit = rule.maximum_speed_mps;
    if (limit && (!robot.load_speed_limit_mps || *limit < *robot.load_speed_limit_mps))
        robot.load_speed_limit_mps = limit;
}

bool valid_observation(const ObservedLoad& load) {
    const auto& item = load.cargo;
    return item.check_mass({}) != mission::MassCheck::InvalidValue &&
           (!item.dimensions || detail::valid_dimensions(*item.dimensions)) &&
           (!load.reference || detail::valid_reference(*load.reference));
}

std::expected<void, RobotIssue> append_geometry(const RobotProfile& profile, const ObservedLoad& load,
                                                traffic::RobotState& robot) {
    auto& contours = *robot.geometry->loads;
    const auto& measured = load.cargo.dimensions;
    const bool complete = measured && load.reference;
    if (complete) contours.push_back(footprint(*measured, *load.reference));

    bool matched = false;
    for (const auto& rule : profile.load_rules) {
        if (!matches(rule, load.cargo)) continue;
        matched = true;
        restrict_speed(robot, rule);
        if (complete) continue;
        // Каждый подходящий вариант должен быть ограничен. Нельзя выбрать самый маленький.
        const auto& size = measured ? measured : rule.limits.dimensions;
        const auto& placement = load.reference ? load.reference : rule.reference;
        if (!size || !placement)
            return std::unexpected(RobotIssue{RobotError::UnboundedLoad, robot.robot_id,
                !size ? "loads.loadDimensions" : "loads.boundingBoxReference"});
        contours.push_back(footprint(*size, *placement));
    }
    if (!matched && !profile.load_rules.empty())
        return std::unexpected(RobotIssue{RobotError::InvalidLoad, robot.robot_id, "loads.loadType/loadPosition"});
    if (!matched && !complete)
        return std::unexpected(RobotIssue{RobotError::UnboundedLoad, robot.robot_id,
            !measured ? "loads.loadDimensions" : "loads.boundingBoxReference"});
    return {};
}

std::expected<void, RobotIssue> observed_loads(const RobotProfile& profile, const std::vector<ObservedLoad>& loads,
                                              RobotInputs& inputs) {
    const auto& id = profile.identity.robot_id;
    inputs.motion.geometry->loads.emplace();
    auto& assignment = inputs.assignment.emplace();
    assignment.robot_id = id;
    assignment.capabilities = profile.capabilities();
    if (loads.size() > profile.load_positions.size())
        return std::unexpected(RobotIssue{RobotError::InvalidLoad, id, "loads"});

    std::set<std::string_view> slots;
    std::set<std::string_view> identifiers;
    for (const auto& load : loads) {
        const auto& cargo = load.cargo;
        if (!valid_observation(load))
            return std::unexpected(RobotIssue{RobotError::InvalidLoad, id, "loads"});
        if (cargo.position && (!std::ranges::contains(profile.load_positions, *cargo.position) ||
                               !slots.insert(*cargo.position).second))
            return std::unexpected(RobotIssue{RobotError::InvalidLoad, id, "loads.loadPosition"});
        if (!cargo.load_id.empty() && !identifiers.insert(cargo.load_id).second)
            return std::unexpected(RobotIssue{RobotError::InvalidLoad, id, "loads.loadId"});
        if (const auto geometry = append_geometry(profile, load, inputs.motion); !geometry)
            return std::unexpected(geometry.error());
        assignment.current_loads.push_back(cargo);
    }
    return {};
}

} // namespace

namespace detail {

bool valid_dimensions(const mission::Dimensions& size) {
    return std::isfinite(size.length_m) && size.length_m > 0. && std::isfinite(size.width_m) && size.width_m > 0. &&
           (!size.height_m || (std::isfinite(*size.height_m) && *size.height_m > 0.));
}

bool valid_reference(const LoadReference& reference) {
    return std::isfinite(reference.center.x) && std::isfinite(reference.center.y) &&
           std::isfinite(reference.bottom_m) && reference.bottom_m >= 0. &&
           (!reference.yaw_rad || std::isfinite(*reference.yaw_rad));
}

std::vector<traffic::LoadFootprint> possible_loads(const RobotProfile& profile) {
    if (profile.load_positions.empty()) return {};
    for (const auto& slot : profile.load_positions) {
        if (std::ranges::none_of(profile.load_rules, [&](const LoadRule& rule) { return applies_to(rule, slot); }))
            return {};
    }
    std::vector<traffic::LoadFootprint> result;
    for (const auto& rule : profile.load_rules) {
        if (!rule.limits.dimensions || !rule.reference) return {};
        result.push_back(footprint(*rule.limits.dimensions, *rule.reference));
    }
    return result;
}

} // namespace detail

std::expected<RobotInputs, RobotIssue> prepare_robot(const RobotProfile& profile, const RobotObservation& observation) {
    const auto& source = profile.identity;
    if (observation.robot_id != source.robot_id)
        return std::unexpected(RobotIssue{RobotError::WrongRobot, observation.robot_id, "robot_id"});
    if (observation.factsheet_at != source.factsheet_at || observation.document_revision != source.document_revision)
        return std::unexpected(RobotIssue{RobotError::StaleFactsheet, source.robot_id, "factsheet_received_at"});

    RobotInputs result;
    auto& robot = result.motion;
    robot.robot_id = source.robot_id;
    robot.max_speed_mps = profile.maximum_speed_mps;
    auto& geometry = robot.geometry.emplace();
    geometry.profile_id = profile.geometry.id;
    geometry.heading_rad = observation.heading_rad;
    if (observation.loads) {
        const auto valid = observed_loads(profile, *observation.loads, result);
        if (!valid) return std::unexpected(valid.error());
    } else {
        if (profile.geometry.possible_loads.empty())
            return std::unexpected(RobotIssue{RobotError::UnboundedLoad, source.robot_id, "loads"});
        for (const auto& rule : profile.load_rules) restrict_speed(robot, rule);
    }
    return result;
}

} // namespace fleet_control::planning::robot
