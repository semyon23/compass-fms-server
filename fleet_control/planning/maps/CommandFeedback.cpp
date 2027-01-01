#include "planning/MapPlanningContext.hpp"

#include <cmath>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;
using dispatch::Delivery;
using dispatch::Handling;
using dispatch::RobotReply;
using snapshots::Milliseconds;

bool matches_visit(const traffic::TransportNetwork& graph, const dispatch::Command& command,
                   const RobotReply& reply) {
    const bool rejected = reply.result == RobotReply::Result::Rejected;
    if (reply.result == RobotReply::Result::Completed) {
        if (command.binding.step.index + 1 != command.binding.mission.requirements.steps.size() ||
            reply.visit != command.next.edges.size() || reply.waiting_for_release) return false;
    } else if (!rejected && reply.result != RobotReply::Result::Accepted) return false;
    if (rejected && !command.previous)
        return !reply.visit && reply.node == command.next.origin && !reply.waiting_for_release;
    const auto& route = rejected ? command.previous->issued : command.next;
    if (command.previous && reply.visit < command.previous->confirmed_visit) return false;
    if (reply.visit > route.base_end || (reply.waiting_for_release && reply.visit != route.base_end)) return false;
    if (!reply.visit) return reply.node == route.origin;
    const auto edge = graph.edges.find(route.edges.at(reply.visit - 1));
    return edge != graph.edges.end() && edge->second.edge.to == reply.node;
}

bool stopped(const traffic::PlanningEnvironment& environment, const dispatch::Command& command,
             const RobotReply& reply, const snapshots::LiveState& state) {
    const auto& facts = state.facts;
    if (!facts.idle || facts.driving || facts.operating || facts.interrupted || facts.route_pending ||
        facts.next_edge || !facts.mission_id.empty() || facts.node_id != reply.node ||
        facts.speed_mps.value_or(0.) != 0. || facts.angular_speed.value_or(0.) != 0.) return false;
    if (!snapshots::at_reported_node(environment, state, command.next, reply.visit)) return false;
    if (reply.result == RobotReply::Result::Rejected) return facts.order_id != command.next.id.order_id;
    return facts.order_id == command.next.id.order_id && facts.order_update == command.order_update &&
           facts.node_sequence % 2 == 0 && facts.node_sequence / 2 == reply.visit;
}

snapshots::ConfirmedMove progress(const dispatch::Command& command, const RobotReply& reply) {
    const bool rejected = reply.result == RobotReply::Result::Rejected;
    return {rejected ? command.previous->issued : command.next, command.binding.mission.mission_id,
            rejected ? command.previous->order_update : command.order_update,
            reply.visit, reply.node, reply.waiting_for_release, command.binding.step.attempt};
}

} // namespace

MapResult<Handling> MapPlanningContext::report_command(const dispatch::Ticket& ticket, dispatch::Report report,
                                                       Milliseconds now) {
    if (!ticket || !ticket->command) return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    const auto& id = ticket->command->next.id.robot_id;
    const auto invalid = std::unexpected(PlanningFailure{MapFailure::InvalidCommand, id});
    const auto it = robots_.find(id);
    if (it == robots_.end() || ticket->checked_on.environment != environment_->id) return invalid;
    auto& robot = it->second;
    if (recovering(id) && report != dispatch::Report{Delivery::CancelledBeforeSend})
        return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, id});
    if (robot.settled && robot.settled->ticket == ticket) {
        if (robot.settled->report == report) return Handling::Duplicate;
        return report_progress(robot, report, now);
    }
    if (!robot.pending || robot.pending->ticket != ticket) return invalid;
    auto& pending = *robot.pending;
    if (now < pending.handed_at.value_or(pending.installed_at))
        return std::unexpected(PlanningFailure{MapFailure::InvalidTime, id});

    if (const auto* delivery = std::get_if<Delivery>(&report)) {
        if (*delivery == Delivery::CancelledBeforeSend) {
            if (pending.handed_at) return invalid;
            return apply_outcome(robot, Handling::CancelledBeforeSend, now);
        }
        if (!pending.handed_at) return invalid;
        if (*delivery == Delivery::Unknown) {
            if (pending.unknown) return Handling::Duplicate;
            return apply_outcome(robot, Handling::Unknown, now);
        }
        if (*delivery != Delivery::Acknowledged) return invalid;
        if (pending.acknowledged) return Handling::Duplicate;
        pending.acknowledged = true;
        return Handling::AwaitingRobot;
    }

    const auto& reply = std::get<RobotReply>(report);
    if (!pending.handed_at || reply.add_attempt != pending.add_attempt ||
        !matches_visit(environment_->network(), *ticket->command, reply)) return invalid;
    if (pending.reply) {
        const auto& prior = *pending.reply;
        if (prior.visit > reply.visit) return invalid;
        // Начальная ревизия 0 в статусе ещё не подтверждает, что робот принял первый order.
        const bool initial = !ticket->command->previous && prior.visit == 0;
        const bool final = reply.result == RobotReply::Result::Completed;
        if (prior.result != reply.result &&
            (prior.result != RobotReply::Result::Accepted || (!initial && !final))) return invalid;
    }
    pending.reply = reply;
    return reconcile_command(robot, now);
}

// За одну ревизию робот может пройти несколько узлов. Повторно применять квитанцию нельзя.
MapResult<Handling> MapPlanningContext::report_progress(Robot& robot, const dispatch::Report& report,
                                                        Milliseconds now) {
    auto& settled = *robot.settled;
    const auto& command = *settled.ticket->command;
    const auto* previous = std::get_if<RobotReply>(&settled.report);
    const auto* next = std::get_if<RobotReply>(&report);
    const auto invalid = std::unexpected(PlanningFailure{MapFailure::InvalidCommand, command.next.id.robot_id});
    if (robot.pending || !robot.move || !previous || !next ||
        previous->result != RobotReply::Result::Accepted || next->result == RobotReply::Result::Rejected ||
        next->add_attempt != previous->add_attempt || robot.move->issued.id != command.next.id ||
        next->visit < previous->visit || next->visit < robot.move->confirmed_visit ||
        !matches_visit(environment_->network(), command, *next)) return invalid;
    // Одинаковое подтверждение может прийти и из потока, и из адресного чтения.
    if (previous->result == next->result && previous->visit == next->visit &&
        previous->waiting_for_release == next->waiting_for_release)
        return Handling::Duplicate;
    if (previous->waiting_for_release && !next->waiting_for_release &&
        next->result != RobotReply::Result::Completed) return invalid;
    if (now < robot.history.latest()->observed_at) return invalid;

    settled.report = report;
    settled.awaiting_progress = true;
    ++robot.revision;
    traffic_changed();
    return reconcile_progress(robot, now);
}

Handling MapPlanningContext::reconcile_progress(Robot& robot, Milliseconds now) {
    auto& settled = *robot.settled;
    const auto& seen = *robot.history.latest();
    if (!robot.move || !robot.verified || robot.expired || seen.observed_at > now ||
        now - seen.observed_at > settled.state_timeout) return Handling::AwaitingState;

    const auto& reply = std::get<RobotReply>(settled.report);
    const auto& command = *settled.ticket->command;
    if (robot.move->issued.id != command.next.id || robot.move->order_update != command.order_update ||
        robot.move->confirmed_visit > reply.visit) return Handling::AwaitingState;
    if (reply.result == RobotReply::Result::Completed) {
        if (robot.load || !command.binding.cargo_confirmed(seen.state, true) ||
            !stopped(*environment_, command, reply, seen.state) ||
            !confirm_stop(command.next.id)) return Handling::AwaitingState;
        settled.awaiting_progress = false;
        return Handling::Progress;
    }
    auto next = *robot.move;
    next.confirmed_visit = reply.visit;
    next.confirmed_node = reply.node;
    next.waiting_for_release = reply.waiting_for_release;
    if (!snapshots::confirms_boundary(*environment_, seen.state, next)) return Handling::AwaitingState;

    robot.move = std::move(next);
    settled.awaiting_progress = false;
    robot.observe_wait(*environment_, observations_.waits(), *robot.move);
    return Handling::Progress;
}

MapResult<Handling> MapPlanningContext::reconcile_command(Robot& robot, Milliseconds now) {
    const auto& pending = *robot.pending;
    const auto& command = *pending.ticket->command;
    const auto& reply = *pending.reply;
    const auto& seen = *robot.history.latest();
    if (!robot.verified || robot.expired || seen.sequence <= pending.after_sequence ||
        seen.observed_at < *pending.handed_at || seen.observed_at > now ||
        now - seen.observed_at > pending.state_timeout ||
        seen.state.stamp.session.dispatch_instance != command.dispatch_instance) return Handling::AwaitingState;

    const bool completed = reply.result == RobotReply::Result::Completed;
    if (completed || (reply.result == RobotReply::Result::Rejected && !command.previous)) {
        if (!stopped(*environment_, command, reply, seen.state) ||
            (completed && (robot.load || !command.binding.cargo_confirmed(seen.state, true))))
            return Handling::AwaitingState;
        return apply_outcome(robot, completed ? Handling::Accepted : Handling::Rejected, now);
    }
    auto move = progress(command, reply);
    if (!snapshots::confirms_boundary(*environment_, seen.state, move)) return Handling::AwaitingState;
    const auto outcome = reply.result == RobotReply::Result::Accepted ? Handling::Accepted : Handling::Rejected;
    return apply_outcome(robot, outcome, now, std::move(move));
}

MapResult<Handling> MapPlanningContext::apply_outcome(Robot& robot, Handling outcome, Milliseconds now,
                                                      std::optional<snapshots::ConfirmedMove> move) {
    auto& pending = *robot.pending;
    const auto& ticket = *pending.ticket;
    traffic::CommandFeedback feedback{ticket.checked_on, dispatch::installed(ticket)};
    switch (outcome) {
    case Handling::Unknown: feedback.receipt.outcome = traffic::CommandOutcome::Unknown; break;
    case Handling::Accepted: feedback.receipt.outcome = traffic::CommandOutcome::Accepted; break;
    case Handling::Rejected: feedback.receipt.outcome = traffic::CommandOutcome::Rejected; break;
    case Handling::CancelledBeforeSend: feedback.receipt.outcome = traffic::CommandOutcome::CancelledBeforeSend; break;
    default: return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    }
    auto next = traffic::TrafficPlanner{}.apply_feedback(*state_, feedback);
    if (!next) return std::unexpected(PlanningFailure{next.error(), ticket.command->next.id.robot_id});
    auto updated = std::make_shared<const traffic::PlanningState>(std::move(*next));
    std::optional<double> after_m;
    if (auto& issue = robot.diagnostics.issue; issue && issue->command_id == ticket.command_id) {
        issue->outcome = feedback.receipt.outcome;
        if (outcome == Handling::Accepted || outcome == Handling::Rejected) issue->acknowledged_at = now;
        if (outcome == Handling::Accepted && issue->before_m) {
            // Сравниваем границы от одной позиции, даже если за время подтверждения робот уехал дальше.
            double distance = *issue->before_m;
            const auto& next_path = ticket.command->next;
            for (auto i = ticket.command->previous_end(); i < next_path.base_end; ++i)
                distance += environment_->network().edges.at(next_path.edges.at(i)).length_m;
            issue->after_m = distance;
        }
        after_m = issue->after_m;
    }
    timeline_.feedback(ticket, outcome, after_m);
    if (outcome == Handling::Unknown) {
        pending.unknown = true;
    } else {
        dispatch::Report final = Delivery::CancelledBeforeSend;
        if (pending.reply) final = std::move(*pending.reply);
        robot.settled = SettledCommand{pending.ticket, std::move(final), pending.state_timeout};
        if (outcome == Handling::Accepted && !move) {
            // До подтверждения стоянки в новом расчёте все выданные права сохраняются.
            robot.wait.interrupt(observations_.waits());
            robot.retired = ticket.command->next.id;
            robot.remember_arrival(ticket.command->next, robot.history.latest()->state.facts.node_sequence / 2);
            robot.binding_stopped = true;
            robot.move.reset();
        } else if (move) {
            if (!robot.move) robot.move_sequence = pending.after_sequence;
            robot.observe_wait(*environment_, observations_.waits(), *move);
            robot.move = std::move(move);
        }
        robot.pending.reset();
    }
    state_ = std::move(updated);
    ++robot.revision;
    pending_validation_.reset();
    movements_.reset();
    traffic_changed();
    return outcome;
}

} // namespace fleet_control::planning
