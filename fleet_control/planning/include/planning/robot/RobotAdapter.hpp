#pragma once

#include "mission_planning_core/AssignmentSnapshot.hpp"
#include "traffic_planning_core/PlanningRequest.hpp"

#include <chrono>
#include <cstdint>
#include <expected>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace fleet_control::planning::robot {

using Revision = std::chrono::sys_time<std::chrono::milliseconds>;

struct RobotIdentity {
    std::string robot_id;
    std::string manufacturer;
    std::string serial_number;
    Revision factsheet_at;
    std::int64_t document_revision{};
};

enum class RobotError {
    RegistryUnavailable, MissingFactsheet, InvalidFactsheet, UnsupportedVersion, WrongRobot, StaleFactsheet,
    MissingBody, InvalidBody, InvalidCapability, InvalidLoad, UnboundedLoad
};

struct RobotIssue {
    RobotError code;
    std::string robot_id;
    std::string field;
};

struct ChargingLimits {
    std::optional<double> critical_percent;
    std::optional<double> minimum_percent;
    std::optional<double> maximum_percent;
    std::optional<std::chrono::seconds> minimum_time;
    bool operator==(const ChargingLimits&) const = default;
};

struct LoadReference {
    traffic_planning_core::Point center;
    double bottom_m{};
    std::optional<double> yaw_rad;
};

struct LoadRule {
    mission_planning_core::LoadProfile limits;
    std::optional<LoadReference> reference;
    std::optional<double> maximum_speed_mps;
};

struct RobotProfile {
    RobotIdentity identity;
    traffic_planning_core::GeometryProfile geometry;
    double maximum_speed_mps{};
    bool supports_edge_speed{};
    ChargingLimits charging;
    std::string robot_class;
    std::vector<mission_planning_core::ActionSignature> actions;
    std::vector<std::string> load_positions;
    double maximum_load_mass_kg{};
    std::vector<LoadRule> load_rules;

    [[nodiscard]] mission_planning_core::RobotCapabilities capabilities() const;
};

struct ObservedLoad {
    mission_planning_core::Load cargo;
    std::optional<LoadReference> reference;
};

struct RobotObservation {
    std::string robot_id;
    Revision factsheet_at;
    std::optional<double> heading_rad;
    std::optional<std::vector<ObservedLoad>> loads;
    std::int64_t document_revision{};
};

// Готовность, подтверждённый узел, выполняемые действия и свежесть добавляет сборщик снимка.
struct RobotInputs {
    traffic_planning_core::RobotState motion;
    // Без наблюдения груза можно защищать габарит, но нельзя считать места свободными.
    std::optional<mission_planning_core::RobotSnapshot> assignment;
};

[[nodiscard]] std::expected<RobotProfile, RobotIssue>
read_profile(RobotIdentity identity, std::string_view factsheet_json);

[[nodiscard]] std::expected<RobotInputs, RobotIssue>
prepare_robot(const RobotProfile& profile, const RobotObservation& observation);

} // namespace fleet_control::planning::robot
