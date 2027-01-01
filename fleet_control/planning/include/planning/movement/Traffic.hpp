#pragma once

#include "planning/dispatch/Commands.hpp"
#include "planning/movement/Review.hpp"
#include "planning/movement/Status.hpp"
#include "planning/recovery/Recovery.hpp"

#include <map>
#include <set>

namespace fleet_control::planning::movement {

// remaining_m в MotionAssessment относится ко всему пути, включая невыданные рёбра.
[[nodiscard]] std::optional<double> remaining_base(const traffic_planning_core::MotionAssessment& assessment,
                                                   const traffic_planning_core::ExecutionState& issued);

struct ReviewRecord {
    snapshots::Milliseconds at;
    std::optional<traffic_planning_core::BaseReview> base;
    traffic_planning_core::Decision decision;
};

struct IssueRecord {
    std::string command_id;
    std::string order_id;
    std::uint32_t order_update;
    snapshots::Milliseconds sent_at;
    std::optional<snapshots::Milliseconds> acknowledged_at{};
    std::optional<double> before_m{};
    std::optional<double> after_m{};
    std::optional<std::size_t> before_end{};
    std::size_t requested_end{};
    traffic_planning_core::CommandOutcome outcome{traffic_planning_core::CommandOutcome::Installed};
};

struct WaitRecord {
    snapshots::Milliseconds since;
    snapshots::Milliseconds reason_since;
    std::set<traffic_planning_core::WaitReason> reasons;
    bool opposing{};
};

[[nodiscard]] std::string wait_id(const std::string& registration, const std::string& mission,
                                  std::size_t step, const WaitRecord& wait);
[[nodiscard]] const char* wait_code(const WaitRecord& wait);
[[nodiscard]] const char* wait_reason(traffic_planning_core::WaitReason reason);

// История ограничена текущим шагом. Изменять её могут только принятые решения Control.
struct Diagnostics {
    std::optional<ReviewRecord> review;
    std::optional<IssueRecord> issue;
    std::optional<WaitRecord> wait;
};

struct Journey {
    std::string mission;
    std::size_t step{};
    std::uint32_t attempt{};
    std::string arrival;
    traffic_planning_core::SnapshotId assignment;
    std::optional<snapshots::ConfirmedMove> confirmed;
    dispatch::Ticket pending;
    bool unknown{};
    Diagnostics history;
};

struct TrafficFrame {
    std::shared_ptr<const traffic_planning_core::PlanningEnvironment> environment;
    std::shared_ptr<const traffic_planning_core::PlanningState> state;
    std::shared_ptr<const Review> review;
    Status status;
    std::map<std::string, Journey> journeys;
    std::map<std::string, snapshots::StateStamp> samples;
    std::set<std::string> recovering;
    recovery::Tickets interruptions;
    bool complete{};
};

} // namespace fleet_control::planning::movement
