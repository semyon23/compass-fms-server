#include "planning/metrics/Timeline.hpp"

#include <algorithm>
#include <utility>

namespace fleet_control::planning::metrics {

Outcome outcome(const Participant& row) {
    if (!row.command) return Outcome::None;
    const auto& command = *row.command;
    using enum dispatch::Handling;
    if (command.outcome == CancelledBeforeSend) return Outcome::Cancelled;
    if (command.outcome == Rejected) return Outcome::Rejected;
    if (command.delivery && command.delivery->ack_us) return Outcome::Accepted;
    if (command.outcome == Accepted) return Outcome::VerifiedWithoutTiming;
    if (command.delivery) return Outcome::Pending;
    return command.handed ? Outcome::Unverified : Outcome::Installed;
}

Delays delays(const Cycle& cycle, const Participant& row) {
    if (!row.command || !row.command->delivery) return {};
    const auto& order = *row.command->delivery;
    Delays result;
    const auto changed = cycle.changes.find(cycle.latest);
    if (cycle.trigger == Trigger::State && changed != cycle.changes.end()) {
        const auto& stamp = changed->second;
        if (stamp.session.dispatch_instance == order.session.dispatch_instance && stamp.dispatch_tick_us &&
            *stamp.dispatch_tick_us >= 0 && *stamp.dispatch_tick_us <= order.queued_us)
            result.to_order = (order.queued_us - *stamp.dispatch_tick_us) / 1000.;
    }
    if (outcome(row) == Outcome::Accepted && order.ack_at && order.queued_us >= 0 && *order.ack_us >= order.queued_us)
        result.to_ack = (*order.ack_us - order.queued_us) / 1000.;
    return result;
}

void Cycle::describe(const movement::Review& review) {
    const auto& result = review.result();
    for (const auto& [id, stamp] : changes) robots[id].sample = stamp;
    for (const auto& group : result.proposals)
        groups.push_back({group.members, group.branches, group.limited, group.branch_limit_reached,
                          group.failure, !group.failure && !group.routes.empty()});
    for (const auto& plan : result.plans) {
        auto& row = robots[plan.robot_id];
        row.mission = plan.request_id;
        row.decision = plan.decision;
        row.reason = plan.reason;
    }
    for (const auto& [id, hold] : review.holds) robots[id].hold = hold;
    for (const auto& id : result.base_checks) robots[id].checked = true;
    for (const auto& motion : result.motion) {
        if (!motion.base_review) continue;
        auto& row = robots[motion.execution.robot_id];
        row.base = motion.base_review;
        row.remaining_m = motion.base_review->remaining_m;
    }
}

void Timeline::changed(const std::string& robot, const snapshots::StateStamp& state) {
    changes_.insert_or_assign(robot, state);
    latest_ = robot;
}

void Timeline::begin(const traffic_planning_core::SnapshotId& id, snapshots::ClockSample now, Trigger trigger) {
    if (!cycles_.empty() && cycles_.back().id.environment != id.environment) {
        cycles_.clear();
        evicted_ = 0;
    }
    if (trigger == Trigger::Inputs)
        trigger = changes_.empty() ? timer_.value_or(trigger) : Trigger::State;
    running_.emplace(Cycle{id, now, trigger});
    // Validation only checks an earlier proposal. Keep changed inputs for the next full plan.
    if (trigger != Trigger::Validation) {
        running_->changes.swap(changes_);
        running_->latest.swap(latest_);
        timer_.reset();
    }
}

Cycle* Timeline::finish(const traffic_planning_core::SnapshotId& id, Completion completion,
                        std::optional<Duration> elapsed) {
    if (!running_ || running_->id != id) return nullptr;
    running_->completion = completion;
    running_->runtime = elapsed;
    if (cycles_.size() == capacity) {
        cycles_.pop_front();
        ++evicted_;
    }
    cycles_.push_back(std::move(*running_));
    running_.reset();
    return &cycles_.back();
}

void Timeline::installed(const traffic_planning_core::SnapshotId& source, const dispatch::Reservation& ticket,
                         const snapshots::StateStamp& state, std::optional<double> remaining_m) {
    const auto found = std::find_if(cycles_.rbegin(), cycles_.rend(), [&](const auto& c) { return c.id == source; });
    if (found == cycles_.rend()) return;
    const auto& draft = *ticket.command;
    const auto& next = draft.next;
    auto& row = found->robots[next.id.robot_id];
    row.mission = draft.binding.mission.mission_id;
    row.sample = state;
    row.remaining_m = remaining_m;
    row.command = Command{ticket.command_id, next.id.order_id, draft.order_update,
                          ticket.checked_on.sequence, next.id.revision, next.base_end};
}

Command* Timeline::find(const dispatch::Reservation& ticket) {
    for (auto it = cycles_.rbegin(); it != cycles_.rend(); ++it) {
        const auto row = it->robots.find(ticket.command->next.id.robot_id);
        if (row == it->robots.end()) continue;
        auto& command = row->second.command;
        if (command && command->id == ticket.command_id && command->checked_on == ticket.checked_on.sequence &&
            it->id.environment == ticket.checked_on.environment) return &*command;
    }
    return nullptr;
}

void Timeline::handed(const dispatch::Reservation& ticket) {
    if (auto* command = find(ticket)) command->handed = true;
}

void Timeline::feedback(const dispatch::Reservation& ticket, dispatch::Handling outcome,
                        std::optional<double> after_m) {
    if (auto* command = find(ticket)) {
        command->outcome = outcome;
        command->after_m = after_m;
    }
}

void Timeline::delivered(const std::string& robot, const Order& event) {
    if (event.registration.empty() || event.queued_us < 0 ||
        (event.ack_us && *event.ack_us < event.queued_us) || event.ack_at.has_value() != event.ack_us.has_value()) return;
    for (auto it = cycles_.rbegin(); it != cycles_.rend(); ++it) {
        const auto row = it->robots.find(robot);
        if (row == it->robots.end()) continue;
        const auto& data = row->second;
        if (!data.command || !data.sample || data.mission != event.mission) continue;
        auto& command = *row->second.command;
        if (command.order != event.order || command.update != event.update || !command.handed ||
            data.sample->registration != event.registration || data.sample->session != event.session ||
            !data.sample->dispatch_tick_us || event.queued_us < *data.sample->dispatch_tick_us) continue;
        if (command.delivery && (command.delivery->queued_us != event.queued_us || command.delivery->ack_us)) return;
        command.delivery = event;
        return;
    }
}

} // namespace fleet_control::planning::metrics
