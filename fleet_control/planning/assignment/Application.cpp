#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <set>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace mission = mission_planning_core;
using snapshots::Milliseconds;

bool same_inputs(const snapshots::SnapshotContext& a, const snapshots::SnapshotContext& b) {
    return a.dispatch_instance == b.dispatch_instance && a.state_timeout == b.state_timeout &&
           a.idle_tolerance_m == b.idle_tolerance_m && a.minimum_robot_gap_m == b.minimum_robot_gap_m &&
           a.start_position_tolerance_m == b.start_position_tolerance_m;
}

bool crossed_wait_threshold(const mission::AssignmentSnapshot& snapshot, mission::QueueTime now,
                            Milliseconds threshold) {
    for (const auto& job : snapshot.missions) {
        if (job.queued_at > mission::QueueTime::max() - threshold) continue;
        const auto due = job.queued_at + threshold;
        if (snapshot.calculation_time < due && due <= now) return true;
    }
    return false;
}

auto find_job(const snapshots::MissionQueue& queue, const std::string& id) {
    return std::ranges::find(queue.missions, id, &mission::MissionRequest::mission_id);
}

MapResult<assignment::Applied> bindings(const MapCalculation& source, const snapshots::MissionQueue& queue,
                                        const mission::AssignmentResult& selection,
                                        std::span<const mission::PairEstimate> estimates,
                                        std::span<const mission::Candidate> accepted) {
    const auto& snapshot = source.inputs.assignments;
    if (accepted.empty()) return assignment::Applied{source.id(), {}, {snapshot.id, {}}};
    const auto invalid = std::unexpected(PlanningFailure{mission::PlanningError::InvalidConfirmation});
    mission::ConfirmedAssignments confirmed{snapshot.id, {}};
    assignment::Applied changes{source.id(), {}, {}};
    std::set<mission::Candidate> seen;
    for (const auto& pair : accepted) {
        if (!seen.insert(pair).second) continue;
        const auto chosen = std::ranges::find(selection.assignments, pair, &mission::Assignment::candidate);
        if (chosen == selection.assignments.end()) return invalid;
        const auto job = find_job(queue, pair.mission_id);
        const auto original = std::ranges::find(snapshot.missions, pair.mission_id, &mission::MissionRequest::mission_id);
        if (job == queue.missions.end() || original == snapshot.missions.end() || job->queued_at != original->queued_at)
            return invalid;
        confirmed.assignments.push_back(pair);
        changes.bindings.push_back({source.id(), *job, *chosen});
    }
    auto review = mission::MissionPlanner{}.review_confirmed(snapshot, estimates, confirmed);
    if (!review) return std::unexpected(PlanningFailure{review.error()});
    for (const auto& skip : review->skips) {
        const auto job = find_job(queue, skip.mission_id);
        if (job == queue.missions.end() || job->queued_at != skip.queued_at) return invalid;
    }
    changes.queue = std::move(*review);
    return changes;
}

} // namespace

bool MapPlanningContext::assignment_current(const assignment::Task& task, snapshots::ClockSample now) const {
    const auto& source = *task.source_;
    if (dirty_ || replacement_ || source.environment != environment_ || source.prior != state_) return false;
    const auto& start = task.context_.clock;
    if (now.elapsed < start.elapsed || now.wall < start.wall ||
        now.elapsed - start.elapsed >= task.policy_.approach_window || source.lost_freshness(now.elapsed))
        return false;
    // Служебное пробуждение само по себе не меняет обстановку на карте.
    if (motion_at_ && start.elapsed < *motion_at_ && *motion_at_ <= now.elapsed) return false;
    return !crossed_wait_threshold(source.inputs.assignments, now.wall, task.policy_.protection_after_wait);
}

MapResult<assignment::Work> MapPlanningContext::begin_assignment(snapshots::SnapshotContext settings,
                                                                  assignment::Policy policy) {
    if (running_) return std::unexpected(PlanningFailure{MapFailure::Running});
    if (replacement_) return std::unexpected(PlanningFailure{MapFailure::OutdatedEnvironment});
    if (policy.time_limit <= Milliseconds::zero() || policy.protection_after_wait < Milliseconds::zero() ||
        policy.approach_window <= Milliseconds::zero() ||
        settings.clock.elapsed >= Milliseconds::max() - policy.approach_window)
        return std::unexpected(PlanningFailure{MapFailure::InvalidAssignmentPolicy});

    if (paused_ && paused_->policy_ == policy && same_inputs(paused_->context_, settings) &&
        assignment_current(*paused_, settings.clock)) {
        // Новый объект задачи отличает поздний ответ предыдущего прохода на том же снимке.
        assignment_ = std::move(paused_);
        running_ = assignment_->source_;
        return assignment_;
    }

    for (const auto& [id, robot] : robots_) {
        if (robot.binding && find_job(queue_, robot.binding->mission.mission_id) != queue_.missions.end())
            return std::unexpected(PlanningFailure{MapFailure::AlreadyAssigned, id});
    }
    const bool pending = needs_review();
    auto work = start(Purpose::Assignment, settings);
    if (!work) return std::unexpected(work.error());
    traffic_pending_ = pending;
    assignment_.reset(new assignment::Task{*work, std::move(settings), policy});
    return assignment_;
}

bool MapPlanningContext::abandon_assignment(const assignment::Work& work) {
    if (!assignment_ || assignment_ != work) return false;
    assignment_.reset();
    running_.reset();
    inputs_changed();
    return true;
}

MapResult<assignment::Applied>
MapPlanningContext::apply_assignments(assignment::Review review, snapshots::ClockSample now,
                                      std::span<const mission::Candidate> accepted) {
    const auto outdated = std::unexpected(PlanningFailure{MapFailure::OutdatedResult});
    if (!assignment_ || assignment_ != review.work_ || !running_) return outdated;
    const auto task = std::move(assignment_);
    const auto source = std::move(running_);
    if (!assignment_current(*task, now)) {
        inputs_changed();
        return outdated;
    }
    if (!review.selection_)
        return std::visit([](auto error) { return std::unexpected(PlanningFailure{error}); }, review.selection_.error());

    auto& selected = *review.selection_;
    if (selected.source != source->inputs.assignments.id || selected.status == mission::AssignmentStatus::NeedsEstimates)
        return outdated;
    auto changes = bindings(*source, queue_, selected, review.estimates_, accepted);
    if (!changes) return std::unexpected(changes.error());

    // Проверяем всю группу перед первым изменением очереди.
    std::set<std::string> assigned;
    for (const auto& binding : changes->bindings) {
        const auto& pair = binding.assignment.candidate;
        const auto* seen = observation(pair.robot_id);
        if (!seen || seen->observed_at > now.elapsed) return outdated;
        const auto& robot = robots_.at(pair.robot_id);
        const bool fresh = now.elapsed - seen->observed_at <= task->context_.state_timeout;
        const auto current = snapshots::assignment_robot(robot.frame(), fresh);
        if (current.availability != mission::Availability::Ready ||
            !std::ranges::contains(current.allowed_mission_types, binding.mission.type)) return outdated;
        assigned.insert(pair.mission_id);
    }

    changes->waiting = std::move(selected.waiting);
    changes->exclusions = std::move(selected.exclusions);
    changes->missing_masses = std::move(selected.missing_masses);
    changes->ranking = std::move(selected.queue);
    changes->evaluated_at_ms = task->context_.clock.wall.time_since_epoch().count();
    changes->partial = selected.status == mission::AssignmentStatus::Partial;
    // A continuation owns its estimates until the next search on the same snapshot.
    if (assigned.empty() && changes->partial) changes->estimates = review.estimates_;
    else changes->estimates = std::move(review.estimates_);

    if (assigned.empty()) {
        assignment_pending_ = !selected.assignments.empty() || selected.status == mission::AssignmentStatus::Partial;
        if (selected.status == mission::AssignmentStatus::Partial) {
            // Ранний выход при проверке входа может не вернуть новой точки поиска.
            auto checkpoint = selected.checkpoint ? selected.checkpoint : task->previous_.checkpoint;
            assignment::Progress progress{std::move(review.estimates_), std::move(checkpoint)};
            paused_.reset(new assignment::Task{source, task->context_, task->policy_, std::move(progress)});
        }
        return changes;
    }

    for (auto& binding : changes->bindings) binding.approach_window = task->policy_.approach_window;
    if (confirm_assignments_ && !confirm_assignments_(*changes, now)) {
        inputs_changed();
        return outdated;
    }

    for (const auto& binding : changes->bindings) {
        const auto& pair = binding.assignment.candidate;
        auto& robot = robots_.at(pair.robot_id);
        robot.diagnostics = {};
        robot.binding = binding;
        // Один и тот же уже принятый State не может получить другой габарит после назначения.
        const auto record = state_->reservations.robots.find(pair.robot_id);
        if (binding.expects_pick() && record != state_->reservations.robots.end() && record->second.occupancy) {
            const auto& stop = record->second.occupancy->stationary;
            robot.awaiting_pick_state = stop && stop->sequence == robot.history.latest()->sequence;
        }
        ++robot.revision;
    }
    for (const auto& skip : changes->queue.skips) {
        auto job = std::ranges::find(queue_.missions, skip.mission_id, &mission::MissionRequest::mission_id);
        job->confirmed_skips = skip.confirmed_skips;
    }
    std::erase_if(queue_.missions, [&](const auto& job) { return assigned.contains(job.mission_id); });
    std::erase_if(queue_.constraints, [&](const auto& rule) { return assigned.contains(rule.mission_id); });
    inputs_changed();
    return changes;
}

const assignment::Binding* MapPlanningContext::binding(const std::string& id) const {
    const auto it = robots_.find(id);
    return it != robots_.end() && it->second.binding ? &*it->second.binding : nullptr;
}

MapResult<> MapPlanningContext::release_assignment(const std::string& id,
                                                  const traffic_planning_core::SnapshotId& source) {
    auto entry = verified_robot(id);
    if (!entry) return std::unexpected(entry.error());
    auto& robot = **entry;
    if (robot.pending) return std::unexpected(PlanningFailure{MapFailure::PendingCommand, id});
    if (!robot.binding || robot.binding->source != source)
        return std::unexpected(PlanningFailure{MapFailure::WrongAssignment, id});
    // Control подтвердил завершение или отмену. Действующие права закрываются отдельно.
    const auto& facts = robot.history.latest()->state.facts;
    if (robot.move || robot.load || robot.retired || !facts.idle || facts.driving || facts.route_pending ||
        facts.next_edge || facts.operating || !facts.mission_id.empty())
        return std::unexpected(PlanningFailure{MapFailure::UnconfirmedStop, id});
    ++robot.revision;
    robot.binding.reset();
    robot.awaiting_pick_state = false;
    robot.add_attempt.reset();
    robot.completion.reset();
    robot.checkpoint_version = 0;
    robot.settled.reset();
    robot.binding_stopped = false;
    inputs_changed();
    return {};
}

} // namespace fleet_control::planning
