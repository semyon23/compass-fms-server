#pragma once

#include "planning/robot/RobotAdapter.hpp"

#include <chrono>
#include <cstdint>
#include <expected>
#include <optional>
#include <string>

namespace fleet_control::planning::snapshots {

using Milliseconds = std::chrono::milliseconds;
using WallTime = std::chrono::sys_time<Milliseconds>;

struct ClockSample {
    WallTime wall;
    Milliseconds elapsed; // Монотонная шкала Control, общая для всех карт.
};

struct Session {
    std::string dispatch_instance;
    std::uint64_t observation_epoch{};
    bool operator==(const Session&) const = default;
};

struct StateStamp {
    Session session;
    std::uint32_t header_id{};
    WallTime received_at; // Время приёма в Dispatch, не время повторной публикации статуса.
    std::string registration{};
    std::optional<std::int64_t> dispatch_tick_us{};
};

struct ReleasedEdge {
    std::string id;
    std::uint32_t sequence{};
    bool operator==(const ReleasedEdge&) const = default;
};

struct MotionFacts {
    std::string map_id;
    std::string node_id;
    traffic_planning_core::Point position;
    std::optional<double> speed_mps;
    std::optional<double> angular_speed;
    std::string mission_id;
    std::string order_id;
    std::uint32_t order_update{};
    std::uint32_t node_sequence{};
    std::optional<ReleasedEdge> next_edge;
    bool route_pending{};
    bool idle{};
    bool driving{};
    bool operating{};
    bool interrupted{};
    bool charging{};
    bool extension_requested{};
    std::optional<double> charge_percent{};
    robot::ChargingLimits charging_limits{};
    bool operator==(const MotionFacts&) const = default;
};

struct LiveState {
    StateStamp stamp;
    MotionFacts facts;
    robot::RobotInputs robot;

    [[nodiscard]] bool valid_reading() const;
};

struct Observation {
    LiveState state;
    std::uint64_t sequence{};  // Счётчик наблюдений Control, независимый от номера снимка карты.
    Milliseconds observed_at{};
};

enum class Change { Updated, Refreshed, Duplicate, OutOfOrder };

enum class Issue {
    NoLiveState, WrongSession, WrongRobot, InvalidTime, InvalidState, WrongProfile, WrongMap,
    DuplicateRobot, UnknownNode, UnverifiedStop, WrongExecution, WrongVisit, OutsideBase, WrongEdge
};

struct Problem {
    Issue issue;
    std::string robot_id;
};

// Один объект на робота и подтверждённое подключение. После разрыва требуется новая сверка.
class ObservationHistory {
public:
    ObservationHistory(std::string robot_id, Session session, std::uint64_t last_sequence = 0);
    [[nodiscard]] std::expected<Change, Problem> accept(LiveState state, ClockSample arrival,
                                                        Milliseconds max_age);
    [[nodiscard]] const std::optional<Observation>& latest() const & { return latest_; }
    const std::optional<Observation>& latest() const && = delete;

private:
    std::string robot_id_;
    Session session_;
    std::uint64_t sequence_;
    std::optional<Observation> latest_;
};

} // namespace fleet_control::planning::snapshots
