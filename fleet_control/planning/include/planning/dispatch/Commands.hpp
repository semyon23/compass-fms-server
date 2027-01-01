#pragma once

#include "planning/assignment/Assignment.hpp"
#include "traffic_planning_core/ExecutionFeedback.hpp"
#include "traffic_planning_core/PlanningEnvironment.hpp"
#include "traffic_planning_core/PlanningResult.hpp"
#include "traffic_planning_core/PlanningState.hpp"

#include <cstddef>
#include <cstdint>
#include <expected>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace fleet_control::planning::dispatch {

enum class Mode { Observe, Prepare };
enum class Issue {
    WrongAssignment, WrongExecution, WrongRoute, WaitingForBoundary, PendingCommand,
    RevisionOverflow, MissingSpeed, InvalidStep, UnsupportedAction, ChangedLimit,
    InvalidJournal, InconsistentCheckpoint, IncompleteInventory
};

// Будущее исполнение хранится отдельно от фактов о принятом роботом заказе.
struct Command {
    traffic_planning_core::Decision decision;
    std::string dispatch_instance;
    assignment::Binding binding;
    std::optional<snapshots::ConfirmedMove> previous;
    traffic_planning_core::ExecutionState next;
    std::uint32_t order_update{};
    std::vector<double> horizon_limits_mps;

    [[nodiscard]] std::size_t previous_end() const { return previous ? previous->issued.base_end : 0; }
    [[nodiscard]] std::uint32_t released_nodes() const { return static_cast<std::uint32_t>(next.base_end + 1); }
};

using Draft = std::shared_ptr<const Command>;

struct Offers {
    traffic_planning_core::SnapshotId source;
    traffic_planning_core::SnapshotId checked_on;
    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> environment;
    std::map<std::string, Draft, std::less<>> commands{};
    std::map<std::string, Issue, std::less<>> deferred{};
};

// Внешний адаптер выбирает только подготовленные запросы. Геометрию изменить при выборе нельзя.
struct Selection {
    std::string robot_id;
    std::string command_id;
};

struct Reservation {
    Draft command;
    std::string command_id;
    traffic_planning_core::SnapshotId checked_on;
};

using Ticket = std::shared_ptr<const Reservation>;
using Tickets = std::vector<Ticket>;

// Ответ RPC не удостоверяет приём заказа роботом.
enum class Delivery { CancelledBeforeSend, Acknowledged, Unknown };
enum class Handling {
    CancelledBeforeSend, AwaitingDispatch, AwaitingRobot, Unknown, AwaitingState, Accepted, Rejected, Duplicate, Progress
};

struct RobotReply {
    enum class Result { Accepted, Rejected, Completed };
    enum class Source { MissionStream, ScopedRead };
    Result result;
    std::size_t visit;
    std::string node;
    bool waiting_for_release{};
    std::uint32_t add_attempt{};
    Source source{Source::MissionStream};
    bool operator==(const RobotReply&) const = default;
};

using Report = std::variant<Delivery, RobotReply>;

[[nodiscard]] std::expected<Command, Issue>
prepare(const traffic_planning_core::PlanningEnvironment& environment, const traffic_planning_core::RobotPlan& plan,
        const assignment::Binding& binding, const snapshots::RobotFrame& robot, std::optional<double> stop_margin_m,
        std::optional<double> start_position_tolerance_m = {});

[[nodiscard]] traffic_planning_core::ExecutionFeedback unissued(const traffic_planning_core::PlanningResult& result,
                                                                const traffic_planning_core::PlanningState& prior);
void admit_passages(traffic_planning_core::ExecutionFeedback& feedback,
                    const traffic_planning_core::PlanningResult& result);
[[nodiscard]] traffic_planning_core::CommandReceipt installed(const Reservation& reservation);

} // namespace fleet_control::planning::dispatch
