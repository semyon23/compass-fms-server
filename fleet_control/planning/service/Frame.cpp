#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <limits>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;

std::vector<traffic::ClearPath> obstructions(const traffic::PlanningResult& result) {
    auto output = result.waiting.clearances;
    for (const auto& group : result.proposals) {
        for (const auto& request : group.clearances) {
            // После назначения отвода группа уже может иметь маршрут. До фактического выезда
            // сохраняем связь с ожидающим, но второй отвод по AwaitingExit не создаём.
            if (group.failure != traffic::PlanningError::RouteBlocked &&
                request.status != traffic::ClearanceStatus::AwaitingExit) continue;
            if (!std::ranges::contains(output, request)) output.push_back(request);
        }
    }
    return output;
}

} // namespace

MapResult<service::Frame> MapPlanningContext::service_frame(snapshots::SnapshotContext settings,
                                                              snapshots::MissionQueue queue) {
    if (!inputs_available_ || inventory_missing_ || !recoveries_.empty() || !state_->unreconciled.empty() ||
        !state_->connection_losses.empty() || !movements_ || replacement_ || running_ || needs_review() ||
        paused_ || pending_validation_ || sequence_ == std::numeric_limits<std::uint64_t>::max())
        return std::unexpected(PlanningFailure{MapFailure::IncompleteInputs});

    if (state_->last_time && settings.clock.elapsed < *state_->last_time)
        return std::unexpected(PlanningFailure{MapFailure::InvalidTime});
    if (!dispatch_instance_.empty() && settings.dispatch_instance != dispatch_instance_)
        return std::unexpected(PlanningFailure{snapshots::Issue::WrongSession});
    settings.sequence = ++sequence_;
    const auto& result = movements_->result();
    service::Frame frame{{}, settings, input_revision_, {}, obstructions(result)};
    std::vector<snapshots::RobotFrame> robots;
    for (const auto& [id, robot] : robots_) {
        if (!robot.verified || !robot.history.latest()) return std::unexpected(PlanningFailure{MapFailure::UnverifiedRobot, id});
        const auto& seen = *robot.history.latest();
        const auto& facts = seen.state.facts;
        frame.readings.emplace(id, service::Reading{seen.state.stamp.session, seen.observed_at, seen.sequence,
                                                    facts.charge_percent, facts.charging_limits});
        if (robot.awaiting_load_state(*state_))
            return std::unexpected(PlanningFailure{MapFailure::AwaitingLoadState, id});
        robots.push_back(robot.planning_frame(*environment_));
        if (robot.binding || robot.retired || robot.recovery_hold || robot.load || robot.pending || robot.expired ||
            robot.awaiting_pick_state || !facts.idle) queue.busy_robots.insert(id);
    }
    std::erase_if(queue.constraints, [&](const auto& rule) { return !robots_.contains(rule.robot_id); });
    auto inputs = snapshots::build_snapshots(*environment_, settings, robots, std::move(queue));
    if (!inputs) return std::unexpected(PlanningFailure{inputs.error().issue, inputs.error().robot_id});
    inputs->traffic.required_exits = result.waiting.returns;
    for (auto& robot : inputs->traffic.robots) robot.revision = robots_.at(robot.robot_id).revision;
    frame.source.reset(new MapCalculation{environment_, state_, std::move(*inputs)});
    return frame;
}

bool MapPlanningContext::service_current(const service::Frame& frame, snapshots::Milliseconds now) const {
    return frame.source && frame.source->environment == environment_ && frame.source->prior == state_ &&
           frame.revision == input_revision_ && !needs_review() && !running_ && !replacement_ &&
           inputs_available_ && !inventory_missing_ && recoveries_.empty() && !pending_validation_ &&
           now >= frame.settings.clock.elapsed && !frame.source->lost_freshness(now) &&
           (!motion_at_ || now < *motion_at_);
}

bool MapPlanningContext::needs_clearance(const std::string& robot, const std::string& waiting) const {
    return movements_ && std::ranges::any_of(obstructions(movements_->result()), [&](const auto& request) {
        return request.status != traffic::ClearanceStatus::NoExit && request.blocker == robot &&
               request.waiting.request_id == waiting;
    });
}

mission_planning_core::RobotSnapshot MapPlanningContext::service_candidate(const std::string& id) const {
    const auto* seen = observation(id);
    if (!seen) return {};
    // При повторной проверке не считаем собственное ещё не отправленное назначение занятостью.
    return snapshots::assignment_robot({*seen, robots_.at(id).access}, true);
}

bool MapPlanningContext::service_start_allowed(const std::string& id, const std::string& mission,
                                                snapshots::ClockSample now, snapshots::Milliseconds timeout) const {
    if (inventory_missing_ || !inputs_available_ || replacement_ || !recoveries_.empty() ||
        !state_->unreconciled.empty() || !state_->connection_losses.empty()) return false;
    const auto it = robots_.find(id);
    if (it == robots_.end()) return false;
    const auto& robot = it->second;
    if (!robot.verified || !robot.history.latest() || robot.expired || robot.move || robot.load || robot.retired || robot.recovery_hold ||
        (robot.binding && robot.binding->mission.mission_id != mission) ||
        (robot.pending && (!robot.binding || robot.pending->handed_at))) return false;
    const auto& seen = *robot.history.latest();
    const auto& facts = seen.state.facts;
    return facts.speed_mps.value_or(0.) == 0. && facts.angular_speed.value_or(0.) == 0. &&
           facts.idle && !facts.interrupted && !facts.operating && !facts.charging && !facts.driving &&
           !facts.route_pending && !facts.next_edge && facts.mission_id.empty() && now.elapsed >= seen.observed_at &&
           now.elapsed - seen.observed_at <= timeout;
}

} // namespace fleet_control::planning
