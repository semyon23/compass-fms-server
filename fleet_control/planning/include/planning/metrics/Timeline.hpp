#pragma once

#include "planning/metrics/PlanningMetrics.hpp"
#include "planning/movement/Traffic.hpp"

#include <deque>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace fleet_control::planning::metrics {

enum class Trigger { Inputs, State, Deadline, Expired, Validation, Recovery };
enum class Completion { Applied, Outdated, Failed };

struct Order {
    std::string mission;
    std::string order;
    std::uint32_t update{};
    snapshots::Session session;
    std::string registration;
    snapshots::WallTime queued_at;
    std::int64_t queued_us{};
    std::optional<snapshots::WallTime> ack_at{};
    std::optional<std::int64_t> ack_us{};
    std::uint32_t header{};
};

struct Command {
    std::string id;
    std::string order;
    std::uint32_t update{};
    std::uint64_t checked_on{};
    std::uint64_t revision{};
    std::size_t end{};
    bool handed{};
    std::optional<dispatch::Handling> outcome{};
    std::optional<Order> delivery{};
    std::optional<double> after_m{};
};

struct Participant {
    std::string mission;
    std::optional<snapshots::StateStamp> sample{};
    std::optional<traffic_planning_core::Decision> decision{};
    std::optional<traffic_planning_core::FlowReason> reason{};
    std::optional<movement::Hold> hold{};
    bool checked{};
    std::optional<traffic_planning_core::BaseReview> base{};
    std::optional<double> remaining_m{};
    std::optional<movement::WaitRecord> wait{};
    std::optional<Command> command{};
};

struct Group {
    std::vector<std::string> robots;
    std::size_t branches;
    bool limited;
    bool branch_limit;
    std::optional<traffic_planning_core::PlanningError> failure;
    bool solved;
};

struct Cycle {
    traffic_planning_core::SnapshotId id;
    snapshots::ClockSample started;
    Trigger trigger{};
    std::map<std::string, snapshots::StateStamp> changes{};
    std::string latest{};
    Completion completion{Completion::Failed};
    std::optional<Duration> runtime{};
    std::vector<Group> groups{};
    std::map<std::string, Participant> robots{};

    void describe(const movement::Review& review);
};

enum class Outcome { None, Installed, Cancelled, Unverified, Pending, Accepted, Rejected, VerifiedWithoutTiming };

struct Delays {
    std::optional<double> to_order{};
    std::optional<double> to_ack{};
};

[[nodiscard]] Outcome outcome(const Participant& row);
[[nodiscard]] Delays delays(const Cycle& cycle, const Participant& row);

// Owned by the map event loop. No routes, geometry or worker snapshots survive a calculation.
class Timeline {
public:
    static constexpr std::size_t capacity = 128;
    void changed(const std::string& robot, const snapshots::StateStamp& state);
    void timer(Trigger cause) { timer_ = cause; }
    void begin(const traffic_planning_core::SnapshotId& id, snapshots::ClockSample now, Trigger trigger);
    Cycle* finish(const traffic_planning_core::SnapshotId& id, Completion completion, std::optional<Duration> elapsed);
    void installed(const traffic_planning_core::SnapshotId& source, const dispatch::Reservation& ticket,
                   const snapshots::StateStamp& state, std::optional<double> remaining_m);
    void handed(const dispatch::Reservation& ticket);
    void feedback(const dispatch::Reservation& ticket, dispatch::Handling outcome, std::optional<double> after_m);
    void delivered(const std::string& robot, const Order& event);
    [[nodiscard]] const auto& cycles() const { return cycles_; }
    [[nodiscard]] std::uint64_t evicted() const { return evicted_; }

private:
    Command* find(const dispatch::Reservation& ticket);
    std::map<std::string, snapshots::StateStamp> changes_;
    std::string latest_;
    std::optional<Trigger> timer_;
    std::optional<Cycle> running_;
    std::deque<Cycle> cycles_;
    std::uint64_t evicted_{};
};

} // namespace fleet_control::planning::metrics
