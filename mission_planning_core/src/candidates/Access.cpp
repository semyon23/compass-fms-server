#include "Access.hpp"

#include <algorithm>

namespace mission_planning_core::candidates {
namespace {

using Reason = ExclusionReason;

bool includes_all(const std::vector<std::string>& available, const std::vector<std::string>& required) {
    return std::ranges::all_of(required, [&](const auto& item) {
        return std::ranges::contains(available, item);
    });
}

} // namespace

std::optional<Reason> robot_denial(const RobotSnapshot& robot, MissionType type) {
    switch (robot.availability) {
        case Availability::Busy: return Reason::Busy;
        case Availability::Charging: return Reason::Charging;
        case Availability::Unavailable: return Reason::Unavailable;
        case Availability::Ready: break;
        default: return Reason::UnknownAvailability;
    }
    if (!robot.start_node_id || robot.start_node_id->empty()) return Reason::MissingStart;
    if (!std::ranges::contains(robot.allowed_mission_types, type)) return Reason::MissionTypeNotAllowed;
    return {};
}

bool supports(const RobotCapabilities& robot, const ActionSignature& action) {
    return std::ranges::any_of(robot.actions, [&](const auto& offered) {
        return offered.type == action.type && offered.scope == action.scope &&
               includes_all(offered.parameter_keys, action.parameter_keys);
    });
}

std::optional<Reason> station_denial(const RobotSnapshot& robot, const StationRequirements& station,
                                     const std::vector<ActionSignature>& actions) {
    const auto& capabilities = robot.capabilities;
    if (station.allowed_robot_ids && !std::ranges::contains(*station.allowed_robot_ids, robot.robot_id))
        return Reason::StationAccess;
    if (!station.allowed_robot_classes.empty() &&
        !std::ranges::contains(station.allowed_robot_classes, capabilities.robot_class))
        return Reason::StationAccess;
    if (!includes_all(capabilities.equipment, station.required_equipment))
        return Reason::MissingEquipment;
    if (!station.allowed_actions.empty()) {
        for (const auto& action : actions)
            if (!std::ranges::contains(station.allowed_actions, action.type)) return Reason::StationAction;
    }
    if (station.transfer_method || station.transfer_side) {
        const auto compatible = [&](const TransferInterface& device) {
            return (!station.transfer_method || device.method == *station.transfer_method) &&
                   (!station.transfer_side || device.side == *station.transfer_side);
        };
        if (!std::ranges::any_of(capabilities.transfers, compatible)) return Reason::TransferInterfaceMismatch;
    }
    return {};
}

} // namespace mission_planning_core::candidates
