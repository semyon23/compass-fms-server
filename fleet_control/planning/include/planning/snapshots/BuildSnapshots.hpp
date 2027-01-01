#pragma once

#include "planning/snapshots/ObservationHistory.hpp"

#include <set>
#include <span>
#include <vector>

namespace fleet_control::planning::snapshots {

struct ConfirmedMove {
    traffic_planning_core::ExecutionState issued;
    std::string mission_id;
    std::uint32_t order_update{}; // VDA orderUpdateId может отличаться от ревизии маршрута Control.
    std::size_t confirmed_visit{};
    std::string confirmed_node;
    bool waiting_for_release{};
    std::uint32_t attempt{1};
    bool operator==(const ConfirmedMove&) const = default;
};

[[nodiscard]] bool continues(const ConfirmedMove& previous, const ConfirmedMove& next);

struct AssignmentAccess {
    mission_planning_core::Availability availability{mission_planning_core::Availability::Unknown};
    std::string reason;
    std::vector<mission_planning_core::MissionType> allowed;
};

struct RobotFrame {
    const Observation& observation;
    AssignmentAccess access;
    std::optional<ConfirmedMove> move{};
    std::optional<std::string> station_id{};
    // Прежний и ожидаемый габариты остаются до подтверждения операции.
    std::vector<traffic_planning_core::LoadFootprint> pending_loads{};
    std::optional<double> pending_speed_limit_mps{};
    bool pending_command{};
    std::optional<std::string> arrival_edge{};
};

struct SnapshotContext {
    std::string dispatch_instance;
    std::uint64_t sequence{};
    ClockSample clock;
    Milliseconds state_timeout{};
    std::optional<double> idle_tolerance_m{};
    double minimum_robot_gap_m{};
    std::optional<double> start_position_tolerance_m{};
};

struct MissionQueue {
    std::vector<mission_planning_core::MissionRequest> missions;
    std::vector<mission_planning_core::PairConstraint> constraints;
    std::set<std::string> busy_robots{}; // Назначение уже записано, State может ещё не содержать заказ.
};

struct PlanningSnapshots {
    mission_planning_core::AssignmentSnapshot assignments;
    traffic_planning_core::PlanningSnapshot traffic;
};

[[nodiscard]] bool at_reported_node(const traffic_planning_core::PlanningEnvironment& environment,
                                    const LiveState& state, const traffic_planning_core::ExecutionState& route,
                                    std::size_t visit);

[[nodiscard]] bool confirms_boundary(const traffic_planning_core::PlanningEnvironment& environment,
                                      const LiveState& state, const ConfirmedMove& move);

[[nodiscard]] mission_planning_core::RobotSnapshot assignment_robot(const RobotFrame& frame, bool fresh);

// Сборка выполняется в потоке владельца карты. Оба результата владеют всеми входными данными.
[[nodiscard]] std::expected<PlanningSnapshots, Problem>
build_snapshots(const traffic_planning_core::PlanningEnvironment& environment, const SnapshotContext& context,
                std::span<const RobotFrame> robots, MissionQueue queue = {});

} // namespace fleet_control::planning::snapshots
