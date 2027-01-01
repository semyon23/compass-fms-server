#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;
using recovery::Status;

bool valid_session(const recovery::Request& request, const snapshots::StateStamp& stamp,
                   const snapshots::Observation* before) {
    const auto& session = stamp.session;
    if (session.dispatch_instance != request.dispatch_instance) return false;
    if (!request.previous || request.previous->dispatch_instance != session.dispatch_instance) return true;
    if (session.observation_epoch != request.previous->observation_epoch)
        return session.observation_epoch > request.previous->observation_epoch;
    // Сбой Database или подписки Control не меняет сессию робота в Dispatch.
    const bool continuous = request.cause == recovery::Cause::Recheck ||
                            request.cause == recovery::Cause::StorageLost ||
                            request.cause == recovery::Cause::StreamLost;
    if (!continuous) return false;
    if (request.last_header && stamp.header_id <= *request.last_header) return false;
    if (!before || before->state.stamp.session != session) return request.last_header.has_value();
    return stamp.header_id > before->state.stamp.header_id;
}

bool stationary(const snapshots::MotionFacts& facts) {
    return facts.idle && !facts.driving && !facts.operating && !facts.next_edge && !facts.route_pending &&
           facts.mission_id.empty() && facts.speed_mps.value_or(0.) == 0. && facts.angular_speed.value_or(0.) == 0.;
}

bool terminal_stop(const traffic::PlanningEnvironment& environment, const snapshots::LiveState& state,
                   const recovery::Execution& proof) {
    const auto& graph = environment.network();
    const auto& facts = state.facts;
    const auto& move = proof.move;
    const auto& route = move.issued;
    if (!stationary(facts) || facts.order_id != route.id.order_id || facts.order_update != move.order_update ||
        facts.node_sequence % 2 || facts.node_sequence / 2 != move.confirmed_visit ||
        facts.node_id != move.confirmed_node || move.waiting_for_release ||
        (proof.status == Status::Completed && move.confirmed_visit != route.edges.size())) return false;
    if (move.confirmed_visit == 0) {
        if (facts.node_id != route.origin) return false;
    } else {
        const auto edge = graph.edges.find(route.edges[move.confirmed_visit - 1]);
        if (edge == graph.edges.end() || edge->second.edge.to != facts.node_id) return false;
    }
    return snapshots::at_reported_node(environment, state, route, move.confirmed_visit);
}

bool matches_execution(const recovery::Request& request, const recovery::Execution& proof) {
    const auto& binding = proof.binding;
    const auto& pair = binding.assignment.candidate;
    const auto& move = proof.move;
    const auto& path = move.issued;
    const auto& id = request.loss.robot_id;
    const auto& environment = request.loss.source.environment;
    if (!binding.destination() || !binding.matches(move) ||
        path.id.environment != environment || path.id.robot_id != id || binding.source.environment != environment ||
        pair.robot_id != id || pair.mission_id != binding.mission.mission_id || pair.mission_id.empty() ||
        move.mission_id != pair.mission_id || !move.attempt || !proof.checkpoint_version ||
        proof.command_id.empty() || !proof.command_ids.contains(proof.command_id) ||
        move.confirmed_visit > path.base_end || path.base_end > path.edges.size() ||
        !std::isfinite(path.stop_margin_m()) || path.stop_margin_m() < 0. || path.command_pending ||
        path.rejected_extension_id || path.pending_extension.has_value() != (proof.status == Status::PendingUpdate))
        return false;
    if (const auto& pending = path.pending_extension)
        return pending->command_id == proof.command_id && pending->end_visit > path.base_end &&
               pending->end_visit <= path.edges.size();
    return true;
}

bool matches_command(const dispatch::Reservation& ticket, const recovery::Execution& proof) {
    const auto& command = *ticket.command;
    if (proof.command_id != ticket.command_id || proof.status == Status::PendingUpdate) return false;
    const bool rejected = proof.status == Status::RejectedUpdate;
    if (rejected && !command.previous) return false;
    const auto& expected = rejected ? command.previous->issued : command.next;
    const auto& actual = proof.move.issued;
    return expected.id == actual.id && expected.origin == actual.origin && expected.edges == actual.edges &&
           expected.base_end == actual.base_end && expected.station_visits == actual.station_visits &&
           expected.issued_speed_limits_mps == actual.issued_speed_limits_mps &&
           proof.move.order_update == (rejected ? command.previous->order_update : command.order_update);
}

} // namespace

bool MapPlanningContext::stage_initial_position(const recovery::Ticket& ticket, const recovery::Evidence& evidence,
                                                snapshots::ClockSample now, snapshots::Milliseconds state_timeout,
                                                snapshots::WallTime inventory_expires_at) {
    if (!ticket || ticket->previous || !std::holds_alternative<recovery::Parked>(evidence.authority)) return false;
    const auto& id = ticket->loss.robot_id;
    const auto slot = recoveries_.find(id);
    if (slot == recoveries_.end() || slot->second.ticket != ticket || slot->second.mismatch ||
        slot->second.staged || robots_.contains(id)) return false;
    const auto reserved = state_->reservations.robots.find(id);
    if (reserved != state_->reservations.robots.end() && (reserved->second.occupancy || reserved->second.route || !reserved->second.committed.empty()))
        return false;

    const auto& [stamp, facts, inputs] = evidence.state;
    const auto age = now.wall - stamp.received_at;
    if (stamp.registration.empty() || inputs.motion.robot_id != id || !valid_session(*ticket, stamp, nullptr) ||
        stamp.received_at < snapshots::WallTime{} || age < snapshots::Milliseconds::zero() || age >= state_timeout ||
        now.elapsed - age < ticket->loss.at || inventory_expires_at <= now.wall ||
        facts.map_id != environment_->id.map_id || !facts.node_id.empty() || !facts.order_id.empty() || facts.node_sequence != 0 ||
        !stationary(facts) || facts.interrupted || facts.charging || facts.extension_requested ||
        !slot->second.remember(stamp)) return false;

    slot->second.initial_position = Recovery::InitialPosition{
        stamp, std::min(stamp.received_at + state_timeout, inventory_expires_at)};
    return true;
}

MapResult<MapPlanningContext::RestoredRobot>
MapPlanningContext::restore_robot(const recovery::Request& request, recovery::Evidence evidence,
                                  snapshots::ClockSample now, snapshots::Milliseconds timeout) const {
    const auto& id = request.loss.robot_id;
    const auto invalid = std::unexpected(PlanningFailure{MapFailure::WrongExecution, id});
    const auto prior = robots_.find(id);
    const auto* before = prior == robots_.end() || !prior->second.history.latest()
        ? nullptr : &*prior->second.history.latest();
    if (!valid_session(request, evidence.state.stamp, before))
        return std::unexpected(PlanningFailure{snapshots::Issue::WrongSession, id});
    if (evidence.state.facts.map_id != environment_->id.map_id)
        return std::unexpected(PlanningFailure{MapFailure::WrongMap, id});
    snapshots::ObservationHistory history{id, evidence.state.stamp.session, before ? before->sequence : 0};
    const auto incoming = std::exchange(evidence.state.robot.motion.incoming_edge_id, std::nullopt);
    const auto change = history.accept(std::move(evidence.state), now, timeout);
    if (!change) return std::unexpected(PlanningFailure{change.error().issue, id});
    const auto& sample = *history.latest();
    if (sample.observed_at < request.loss.at || now.elapsed - sample.observed_at > timeout ||
        (before && sample.observed_at < before->observed_at))
        return std::unexpected(PlanningFailure{MapFailure::StaleRecovery, id});
    if (sample.state.facts.interrupted || !environment_->profiles().contains(sample.state.robot.motion.geometry->profile_id))
        return std::unexpected(PlanningFailure{MapFailure::UnverifiedRobot, id});

    RestoredRobot result{prior == robots_.end() ? Robot{std::move(history)} : prior->second};
    auto& robot = result.robot;
    if (prior != robots_.end()) robot.history = std::move(history);
    const auto& seen = *robot.history.latest();
    robot.check_arrival();
    if (incoming)
        robot.arrival = Arrival{*incoming, seen.state.facts.node_id, seen.state.stamp.registration,
                                environment_->id.map_version};
    robot.verified = true;
    robot.awaiting_pick_state = false;
    robot.expired = false;
    ++robot.revision;
    auto* proof = std::get_if<recovery::Execution>(&evidence.authority);
    if (!proof) {
        const auto record = state_->reservations.robots.find(id);
        if (!stationary(seen.state.facts) || robot.move || robot.pending || robot.retired || robot.recovery_hold ||
            (record != state_->reservations.robots.end() && record->second.route))
            return std::unexpected(PlanningFailure{MapFailure::UnconfirmedStop, id});
        return result;
    }
    if (!matches_execution(request, *proof) || proof->checkpoint_version < robot.checkpoint_version ||
        (robot.completion && robot.completion->status != proof->status) ||
        (robot.recovery_hold && !proof->command_ids.contains(*robot.recovery_hold)) ||
        (robot.add_attempt && robot.add_attempt != proof->add_attempt) ||
        (robot.binding && (robot.binding->source != proof->binding.source ||
                           robot.binding->assignment.candidate != proof->binding.assignment.candidate)) ||
        (robot.binding_stopped && !proof->terminal())) return invalid;
    const auto conflicting = [&](const Robot& other) {
        return other.binding && other.binding->mission.mission_id == proof->move.mission_id;
    };
    for (const auto& [other, entry] : robots_)
        if (other != id && conflicting(entry)) return std::unexpected(PlanningFailure{MapFailure::AlreadyAssigned, id});
    for (const auto& [other, slot] : recoveries_)
        if (other != id && slot.staged && conflicting(slot.staged->robot))
            return std::unexpected(PlanningFailure{MapFailure::AlreadyAssigned, id});

    auto& move = proof->move;
    if (robot.pending) {
        const auto& pending = *robot.pending;
        if (!pending.handed_at || seen.observed_at < *pending.handed_at || seen.sequence <= pending.after_sequence ||
            pending.add_attempt != proof->add_attempt || !matches_command(*pending.ticket, *proof)) return invalid;
        if (pending.reply && (pending.reply->visit > move.confirmed_visit ||
            (pending.reply->result == dispatch::RobotReply::Result::Rejected) !=
                (proof->status == Status::RejectedUpdate) ||
            (pending.reply->result == dispatch::RobotReply::Result::Completed && proof->status != Status::Completed)))
            return invalid;
        auto receipt = dispatch::installed(*pending.ticket);
        receipt.outcome = proof->status == Status::RejectedUpdate
            ? traffic::CommandOutcome::Rejected : traffic::CommandOutcome::Accepted;
        result.outcome = traffic::CommandFeedback{pending.ticket->checked_on, std::move(receipt)};
        robot.pending.reset();
    } else if (robot.move && robot.move->issued.pending_extension && proof->status == Status::RejectedUpdate) {
        move.issued.rejected_extension_id = proof->command_id;
    }
    if (robot.move && !snapshots::continues(*robot.move, move)) {
        if (!robot.binding || robot.retired || !proof->binding.follows(*robot.binding, *robot.move, move))
            return invalid;
        robot.retired = robot.move->issued.id;
        if (robot.binding->step.index != proof->binding.step.index)
            robot.remember_arrival(robot.move->issued, robot.move->issued.base_end);
    }
    if (!proof->binding.cargo_confirmed(seen.state, proof->status == Status::Completed))
        return std::unexpected(PlanningFailure{MapFailure::UnconfirmedLoad, id});
    if (robot.move && robot.move->issued.pending_extension &&
        !proof->command_ids.contains(robot.move->issued.pending_extension->command_id)) return invalid;
    if (proof->terminal()) {
        if (!terminal_stop(*environment_, seen.state, *proof))
            return std::unexpected(PlanningFailure{MapFailure::UnconfirmedStop, id});
        robot.completion = recovery::Completion{proof->status, move.mission_id, proof->add_attempt,
                                                 proof->checkpoint_version, std::move(proof->command_ids)};
        if (!robot.retired) robot.retired = move.issued.id;
        robot.remember_arrival(move.issued, move.confirmed_visit);
        robot.move.reset();
    } else {
        if (!snapshots::confirms_boundary(*environment_, seen.state, move)) return invalid;
        robot.move = std::move(move);
        robot.move_sequence = seen.sequence;
    }
    robot.settled.reset();
    robot.binding = std::move(proof->binding);
    robot.binding_stopped = proof->terminal();
    robot.recovery_hold = proof->held() ? std::optional{proof->command_id} : std::nullopt;
    robot.checkpoint_version = proof->checkpoint_version;
    robot.add_attempt = proof->add_attempt;
    result.command_ids = std::move(proof->command_ids);
    return result;
}

} // namespace fleet_control::planning
