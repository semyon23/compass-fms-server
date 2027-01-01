#include "planning/ReviewSchedule.hpp"

#include <optional>
#include <stdexcept>

namespace fleet_control::planning {
namespace {

using Time = snapshots::Milliseconds;

void consider(std::optional<Time>& next, Time deadline) {
    if (!next || deadline < *next) next = deadline;
}

} // namespace

std::optional<Time> MapPlanningContext::advance_time(Time now, Time state_timeout) {
    // Свежий State без изменения фактов может продлить достоверность на карте,
    // но рабочий поток всё ещё использует старую отметку своего снимка.
    if (running_ && !dirty_ && running_->lost_freshness(now) &&
        !running_->lost_freshness(running_->inputs.traffic.now)) {
        traffic_changed();
    }
    if (motion_at_ && *motion_at_ <= now) {
        timeline_.timer(metrics::Trigger::Deadline);
        motion_at_.reset();
        traffic_changed();
    }
    auto next = motion_at_;
    for (auto& [id, robot] : robots_) {
        if (!robot.verified || robot.expired) continue;
        const auto observed = robot.history.latest()->observed_at;
        // На самой границе State ещё действителен. Не переполняем шкалу времени.
        if (observed >= Time::max() - state_timeout) continue;
        const auto expiry = observed + state_timeout + Time{1};
        if (now < expiry) {
            consider(next, expiry);
            continue;
        }
        robot.wait.interrupt(observations_.waits());
        timeline_.timer(metrics::Trigger::Expired);
        robot.expired = true;
        inputs_changed();
    }
    return next;
}

ReviewSchedule::ReviewSchedule(Time interval, Time state_timeout)
    : interval_(interval), state_timeout_(state_timeout) {
    if (interval <= Time::zero() || state_timeout <= Time::zero())
        throw std::invalid_argument("Planning intervals must be positive");
}

void ReviewSchedule::change_interval(Time interval) {
    if (interval <= Time::zero()) throw std::invalid_argument("Invalid review interval");
    interval_ = interval;
    control_at_.reset();
    request();
}

void ReviewSchedule::request() {
    if (status_ == Status::Idle) status_ = Status::Requested;
}

std::optional<Time> ReviewSchedule::check(MapPlanningContext& map, Time now) {
    const auto revision = map.input_revision();
    auto next = map.advance_time(now, state_timeout_);
    if (revision != map.input_revision()) request();

    if (!control_at_ || now >= *control_at_) {
        if (control_at_ && map.has_paused_assignment() && map.needs_assignment()) request();
        control_at_.reset();
        if (now <= Time::max() - interval_) control_at_ = now + interval_;
    }
    if (control_at_) consider(next, *control_at_);
    return next;
}

bool ReviewSchedule::enqueue_if_ready(const MapPlanningContext& map) {
    if (status_ != Status::Requested || map.running()) return false;
    status_ = Status::Queued;
    return true;
}

std::optional<PlanningStep> ReviewSchedule::take(const MapPlanningContext& map) {
    if (status_ != Status::Queued) return {};
    if (map.running()) {
        status_ = Status::Requested;
        return {};
    }
    status_ = Status::Idle;
    if (!map.inputs_available()) return {};
    if (map.can_replace()) return PlanningStep::Replace;
    if (map.needs_review()) return PlanningStep::Assess;
    if (map.needs_assignment()) return PlanningStep::Assign;
    return {};
}

} // namespace fleet_control::planning
