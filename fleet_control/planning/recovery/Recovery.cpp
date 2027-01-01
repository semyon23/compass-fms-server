#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <limits>
#include <utility>
#include <vector>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;
using snapshots::Milliseconds;

bool covers(const traffic::PlanningState& state, const traffic::ExecutionState& issued) {
    const auto it = state.reservations.robots.find(issued.id.robot_id);
    if (it == state.reservations.robots.end() || !it->second.route) return false;
    const auto& route = *it->second.route;
    const auto end = issued.pending_extension ? issued.pending_extension->end_visit :
                     issued.command_pending ? issued.edges.size() : issued.base_end;
    return route.execution.same_step(issued.id) && route.origin == issued.origin && route.edges.size() >= end &&
           issued.edges.size() >= end &&
           std::equal(issued.edges.begin(), issued.edges.begin() + end, route.edges.begin());
}

} // namespace

void MapPlanningContext::require_inventory(bool required) {
    if (inventory_missing_ == required) return;
    inventory_missing_ = required;
    pending_validation_.reset();
    inputs_changed();
}

std::optional<snapshots::Session> MapPlanningContext::previous_session(const std::string& id) const {
    if (const auto prior = recoveries_.find(id); prior != recoveries_.end()) {
        if (const auto& newest = prior->second.newest) return newest->session;
        return prior->second.ticket->previous;
    }
    const auto it = robots_.find(id);
    if (it == robots_.end() || !it->second.history.latest()) return {};
    return it->second.history.latest()->state.stamp.session;
}

MapResult<recovery::Tickets> MapPlanningContext::restart(const std::string& instance,
    std::span<const std::string> roster, Milliseconds now, recovery::Cause cause) {
    if (cause != recovery::Cause::Restart && cause != recovery::Cause::StorageLost &&
        cause != recovery::Cause::StreamLost)
        return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    // Даже отсутствующий в новом списке робот мог получить команду до перезапуска.
    std::set<std::string> ids{roster.begin(), roster.end()};
    for (const auto& [id, robot] : robots_) ids.insert(id);
    for (const auto& [id, slot] : recoveries_) ids.insert(id);
    for (const auto& [id, rights] : state_->reservations.robots) ids.insert(id);
    if (ids.empty() && inventory_missing_ && !instance.empty()) {
        // На пустой по данным Control карте ещё могут быть открытые команды в Database.
        dispatch_instance_ = instance;
        return recovery::Tickets{};
    }
    auto tickets = interrupt_group(ids, instance, now, cause);
    if (tickets) dispatch_instance_ = instance;
    return tickets;
}

MapResult<recovery::Ticket> MapPlanningContext::interrupt(const std::string& id, std::string instance,
                                                         Milliseconds now, recovery::Cause cause) {
    if (cause == recovery::Cause::Recheck && recovering(id))
        return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, id});
    if (!dispatch_instance_.empty() && instance != dispatch_instance_)
        return std::unexpected(PlanningFailure{snapshots::Issue::WrongSession, id});
    auto tickets = interrupt_group({id}, instance, now, cause);
    if (!tickets) return std::unexpected(tickets.error());
    return tickets->at(id);
}

MapResult<recovery::Tickets> MapPlanningContext::interrupt_group(const std::set<std::string>& ids,
    const std::string& instance, Milliseconds now, recovery::Cause cause) {
    if (instance.empty()) return std::unexpected(PlanningFailure{snapshots::Issue::WrongSession});
    if (ids.size() > std::numeric_limits<std::uint64_t>::max() - sequence_)
        return std::unexpected(PlanningFailure{MapFailure::SequenceExhausted});
    recovery::Tickets tickets;
    std::vector<traffic::Interruption> events;
    events.reserve(ids.size());
    auto sequence = sequence_;
    for (const auto& id : ids) {
        const auto it = robots_.find(id);
        const bool missing = cause == recovery::Cause::MissingJournal || cause == recovery::Cause::Restart ||
            it == robots_.end() || (it->second.move && !covers(*state_, it->second.move->issued));
        const auto reason = missing ? traffic::Reconciliation::MissingHistory : traffic::Reconciliation::Disconnected;
        events.push_back({{environment_->id, ++sequence}, now, id, reason});
        recovery::Request request{events.back(), instance, previous_session(id), cause};
        if (const auto old = recoveries_.find(id); old != recoveries_.end()) {
            const auto& prior = *old->second.ticket;
            if (const auto& seen = old->second.newest) request.last_header = seen->header_id;
            else request.last_header = prior.last_header;
            // Повторная потеря хранилища не отменяет требование новой сессии после обрыва связи.
            if ((cause == recovery::Cause::StorageLost || cause == recovery::Cause::StreamLost) &&
                prior.cause == recovery::Cause::LinkLost && request.previous == prior.previous)
                request.cause = recovery::Cause::LinkLost;
        }
        tickets.emplace(id, std::make_shared<const recovery::Request>(std::move(request)));
    }
    auto next = traffic::TrafficPlanner{}.interrupt(*state_, events);
    if (!next) return std::unexpected(PlanningFailure{next.error()});
    auto updated = std::make_shared<const traffic::PlanningState>(std::move(*next));
    for (const auto& [id, ticket] : tickets) {
        if (const auto it = robots_.find(id); it != robots_.end()) {
            it->second.verified = false;
            it->second.wait.interrupt(observations_.waits());
        }
        recoveries_.insert_or_assign(id, Recovery{ticket});
    }
    state_ = std::move(updated);
    sequence_ = sequence;
    pending_validation_.reset();
    movements_.reset();
    inputs_changed();
    return tickets;
}

bool MapPlanningContext::Recovery::remember(const snapshots::StateStamp& stamp) {
    if (stamp.session.dispatch_instance != ticket->dispatch_instance) return false;
    if (ticket->previous && ticket->previous->dispatch_instance == stamp.session.dispatch_instance &&
        stamp.session.observation_epoch < ticket->previous->observation_epoch) return false;
    if (newest) {
        if (stamp.session.observation_epoch < newest->session.observation_epoch) return false;
        if (stamp.session == newest->session &&
            (stamp.header_id < newest->header_id || stamp.received_at < newest->received_at ||
             (stamp.header_id == newest->header_id && stamp.received_at != newest->received_at))) return false;
    }
    newest = stamp;
    return true;
}

MapResult<> MapPlanningContext::stage_recovery(const recovery::Ticket& ticket, recovery::Evidence evidence,
                                               snapshots::ClockSample now, Milliseconds timeout) {
    if (!ticket) return std::unexpected(PlanningFailure{MapFailure::StaleRecovery});
    const auto& id = ticket->loss.robot_id;
    const auto slot = recoveries_.find(id);
    if (slot == recoveries_.end() || slot->second.ticket != ticket)
        return std::unexpected(PlanningFailure{MapFailure::StaleRecovery, id});
    slot->second.initial_position.reset();
    auto& staged = slot->second.staged;
    if (evidence.state.robot.motion.robot_id != id || !slot->second.remember(evidence.state.stamp))
        return std::unexpected(PlanningFailure{MapFailure::StaleRecovery, id});
    const auto* execution = std::get_if<recovery::Execution>(&evidence.authority);
    const auto version = execution ? execution->checkpoint_version : 0;
    if (version < slot->second.checkpoint_version) {
        if (staged) {
            staged.reset();
            inputs_changed();
        }
        return std::unexpected(PlanningFailure{MapFailure::StaleRecovery, id});
    }
    auto restored = restore_robot(*ticket, std::move(evidence), now, timeout);
    if (restored) slot->second.mismatch = false;
    else if (const auto* failure = std::get_if<MapFailure>(&restored.error().reason);
             failure && (*failure == MapFailure::WrongMap || *failure == MapFailure::WrongExecution ||
                         *failure == MapFailure::AlreadyAssigned))
        slot->second.mismatch = true;
    if (staged || restored) {
        staged.reset();
        pending_validation_.reset();
        inputs_changed();
    }
    if (!restored) return std::unexpected(restored.error());
    slot->second.checkpoint_version = version;
    staged = std::move(*restored);
    return {};
}

void MapPlanningContext::clear_initial_position(const recovery::Ticket& ticket) {
    if (!ticket) return;
    const auto it = recoveries_.find(ticket->loss.robot_id);
    if (it != recoveries_.end() && it->second.ticket == ticket) it->second.initial_position.reset();
}

bool MapPlanningContext::initial_position_ready(const std::string& robot, const snapshots::StateStamp& stamp,
                                                snapshots::WallTime now) const {
    const auto it = recoveries_.find(robot);
    if (it == recoveries_.end() || !it->second.initial_position || inventory_missing_ || has_replacement()) return false;
    const auto& proof = *it->second.initial_position;
    const auto& saved = proof.state;
    return saved.session == stamp.session && saved.header_id == stamp.header_id &&
           saved.received_at == stamp.received_at && saved.registration == stamp.registration &&
           now >= saved.received_at && now < proof.expires_at;
}

void MapPlanningContext::recovery_mismatch(const recovery::Ticket& ticket) {
    if (!ticket) return;
    auto it = recoveries_.find(ticket->loss.robot_id);
    if (it == recoveries_.end() || it->second.ticket != ticket) return;
    it->second.initial_position.reset();
    it->second.mismatch = true;
    if (it->second.staged) {
        it->second.staged.reset();
        pending_validation_.reset();
        inputs_changed();
    }
}

MapPlanningContext::RobotReview MapPlanningContext::robot_review(const std::string& id) const {
    if (const auto slot = recoveries_.find(id); slot != recoveries_.end())
        return {slot->second.ticket, slot->second.mismatch, true, false};
    const auto it = robots_.find(id);
    if (it == robots_.end()) return {};
    const auto& robot = it->second;
    return {robot.restored_by, static_cast<bool>(robot.recovery_hold),
            robot.pending || robot.recovery_hold || robot.completion || robot.retired,
            robot.verified && !robot.expired};
}

bool MapPlanningContext::recovered(const recovery::Ticket& ticket) const {
    if (!ticket) return false;
    const auto& id = ticket->loss.robot_id;
    const auto it = robots_.find(id);
    return it != robots_.end() && !recovering(id) && it->second.restored_by == ticket;
}

bool MapPlanningContext::recovery_staged(const recovery::Ticket& ticket) const {
    if (!ticket) return false;
    const auto it = recoveries_.find(ticket->loss.robot_id);
    return it != recoveries_.end() && it->second.ticket == ticket && it->second.staged.has_value();
}

bool MapPlanningContext::can_resume(const recovery::Ticket& ticket) const {
    if (inventory_missing_ || !recovered(ticket)) return false;
    const auto& robot = robots_.at(ticket->loss.robot_id);
    return robot.verified && !robot.expired && !robot.completion && !robot.recovery_hold && !robot.pending;
}

const recovery::Completion* MapPlanningContext::recovered_completion(const std::string& id) const {
    const auto it = robots_.find(id);
    if (it == robots_.end() || recovering(id) || !it->second.completion) return nullptr;
    return &*it->second.completion;
}

bool MapPlanningContext::recovery_ready() const {
    return std::ranges::any_of(recoveries_, [](const auto& entry) { return entry.second.staged.has_value(); });
}

MapResult<> MapPlanningContext::prepare_recovery(MapCalculation& work) const {
    // Ответ команды меняет только рабочую копию. При ошибке геометрии сохраняется вся прежняя base.
    work.command_mode = dispatch::Mode::Observe;
    work.admission.reset();
    auto prior = *state_;
    for (const auto& [id, slot] : recoveries_) {
        if (!slot.staged) continue;
        const auto& candidate = *slot.staged;
        const auto& seen = *candidate.robot.history.latest();
        auto& snapshot = work.inputs.traffic;
        snapshot.recovery[id] = traffic::Reconciliation::Verified;
        snapshot.reconnections[id] = {slot.ticket->loss.source.sequence, seen.sequence};
        if (candidate.outcome) {
            auto result = traffic::TrafficPlanner{}.apply_feedback(prior, *candidate.outcome);
            if (!result) return std::unexpected(PlanningFailure{result.error(), id});
            prior = std::move(*result);
        }
        if (candidate.robot.move) {
            auto& history = prior.commands[id];
            history.execution = candidate.robot.move->issued.id;
            history.ids.insert(candidate.command_ids.begin(), candidate.command_ids.end());
        }
    }
    work.prior = std::make_shared<const traffic::PlanningState>(std::move(prior));
    return {};
}

void MapPlanningContext::finish_recovery(const MapCalculation& work) {
    for (const auto& [id, reply] : work.inputs.traffic.reconnections) {
        auto& slot = recoveries_.at(id);
        auto& robot = slot.staged->robot;
        robot.restored_by = slot.ticket;
        if (robot.binding) {
            const auto& mission = robot.binding->mission.mission_id;
            std::erase_if(queue_.missions, [&](const auto& job) { return job.mission_id == mission; });
            std::erase_if(queue_.constraints, [&](const auto& rule) { return rule.mission_id == mission; });
        }
        robots_.insert_or_assign(id, std::move(robot));
        recoveries_.erase(id);
        assignment_pending_ = true;
    }
}

} // namespace fleet_control::planning
