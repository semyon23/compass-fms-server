#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <set>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;
using snapshots::Milliseconds;

// После записи в журнал отправка может задержаться. Храним срок, а не весь снимок карты.
Milliseconds expires_at(const MapCalculation& work, const traffic::PlanningResult& result) {
    auto limit = Milliseconds::max();
    const auto observe = [&](Milliseconds at, Milliseconds age) {
        if (at >= Milliseconds::max() - age || at + age < result.now) return;
        limit = std::min(limit, at + age + Milliseconds{1});
    };
    for (const auto& robot : work.inputs.traffic.robots) {
        if (const auto& stop = robot.stationary) observe(stop->observed_at, stop->max_age);
    }
    for (const auto& move : work.inputs.traffic.executions) {
        if (move.observation) observe(move.observation->observed_at, move.max_observation_age);
    }
    for (const auto& motion : result.motion) {
        if (motion.review_at > result.now) limit = std::min(limit, *motion.review_at);
    }
    for (const auto& plan : result.plans) {
        if (plan.review_at > result.now) limit = std::min(limit, *plan.review_at);
    }
    if (work.to_validate) {
        const auto& original = work.to_validate->result();
        for (const auto& plan : original.plans) {
            if (plan.review_at > original.now && *plan.review_at > result.now)
                limit = std::min(limit, *plan.review_at);
        }
    }
    return limit;
}

bool protected_by(const traffic::PlanningState& state, const dispatch::Reservation& reservation) {
    const auto& path = reservation.command->next;
    const auto found = state.reservations.robots.find(path.id.robot_id);
    if (found == state.reservations.robots.end()) return false;
    const auto& route = found->second.route;
    return route && route->execution == path.id && route->pending &&
           route->pending->command_id == reservation.command_id && route->pending->end_visit == path.base_end;
}

} // namespace

std::shared_ptr<const dispatch::Offers> MapPlanningContext::command_offers() const {
    return window_ ? window_->offers : nullptr;
}

void MapPlanningContext::offer_commands(const Calculation& work, const MapReview& review, Milliseconds now) {
    const auto& checked = review.validation;
    if (!state_->unreconciled.empty() || work->command_mode != dispatch::Mode::Prepare ||
        !checked || checked->checked_on != work->id() ||
        checked->grants.empty() || replacement_ || work->environment != environment_) return;

    auto result = checked->checked_result;
    if (!work->to_validate && review.movements)
        result = std::shared_ptr<const traffic::PlanningResult>{review.movements->decisions,
                                                                &review.movements->result()};
    if (!result || result->source != work->id() || result->based_on != work->prior->last_applied) return;

    const auto expiry = expires_at(*work, *result);
    if (now >= expiry) return;
    dispatch::Offers offers{checked->source, checked->checked_on, environment_};
    for (const auto& plan : checked->grants) {
        const auto& robot = robots_.at(plan.robot_id);
        if (!robot.binding || work->holds.contains(plan.robot_id) || !may_move(*robot.binding)) continue;
        auto command = dispatch::prepare(*environment_, plan, *robot.binding, robot.frame(),
                                         work->execution_tolerance_m, work->start_position_tolerance_m);
        if (command) offers.commands.emplace(plan.robot_id, std::make_shared<const dispatch::Command>(std::move(*command)));
        else offers.deferred.emplace(plan.robot_id, command.error());
    }
    window_ = CommandWindow{work, result, std::make_shared<const dispatch::Offers>(std::move(offers)), now, expiry};
}

MapResult<dispatch::Tickets>
MapPlanningContext::install_commands(const dispatch::Offers& offers, std::span<const dispatch::Selection> selected,
                                     Milliseconds now) {
    if (!window_ || window_->offers.get() != &offers || running_ || replacement_ ||
        now < window_->checked_at || now >= window_->expires_at ||
        (window_->work->to_validate ? state_ != window_->work->prior : state_->last_applied != offers.checked_on))
        return std::unexpected(PlanningFailure{MapFailure::OutdatedResult});
    if (selected.empty()) {
        window_.reset();
        return dispatch::Tickets{};
    }

    auto feedback = dispatch::unissued(*window_->result, *window_->work->prior);
    dispatch::Tickets tickets;
    std::set<std::string> ids;
    for (const auto& [robot, id] : selected) {
        const auto draft = offers.commands.find(robot);
        if (draft == offers.commands.end() || id.empty() || !ids.insert(id).second || robots_.at(robot).pending)
            return std::unexpected(PlanningFailure{MapFailure::InvalidCommand, robot});
        if (!may_move(draft->second->binding))
            return std::unexpected(PlanningFailure{MapFailure::OutdatedResult, robot});
        auto& receipt = feedback.commands->at(robot);
        if (receipt.outcome != traffic::CommandOutcome::NotIssued)
            return std::unexpected(PlanningFailure{MapFailure::InvalidCommand, robot});
        const dispatch::Reservation reservation{draft->second, id, offers.checked_on};
        auto ticket = std::make_shared<const dispatch::Reservation>(reservation);
        receipt = dispatch::installed(*ticket);
        tickets.push_back(std::move(ticket));
    }

    dispatch::admit_passages(feedback, *window_->result);
    // Пересобираем состояние из входа этого прохода, без повторного применения к состоянию NotIssued.
    auto next = traffic::TrafficPlanner{}.apply_feedback(*window_->work->prior, *window_->result, feedback);
    if (!next) return std::unexpected(PlanningFailure{next.error()});
    const auto source = offers.source;
    const auto published = window_->result;
    const auto expiry = window_->expires_at;
    const auto timeout = window_->work->state_timeout;
    state_ = std::make_shared<const traffic::PlanningState>(std::move(*next));
    traffic_changed();
    movements_.reset();
    for (const auto& ticket : tickets) {
        auto& robot = robots_.at(ticket->command->next.id.robot_id);
        robot.pending = PendingCommand{ticket, input_revision_, now, expiry, timeout};
        if (const auto& previous = ticket->command->previous) {
            for (const auto& assessment : published->motion) {
                if (assessment.execution == previous->issued.id)
                    robot.pending->before_m = movement::remaining_base(assessment, previous->issued);
            }
        } else robot.pending->before_m = 0.;
        timeline_.installed(source, *ticket, robot.history.latest()->state.stamp, robot.pending->before_m);
        robot.settled.reset();
        ++robot.revision;
    }
    return tickets;
}

MapResult<> MapPlanningContext::check_command(const dispatch::Ticket& ticket, Milliseconds now,
                                               std::uint32_t add_attempt) const {
    if (!ticket || !ticket->command) return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    const auto& robot = ticket->command->next.id.robot_id;
    const auto entry = robots_.find(robot);
    if (entry == robots_.end() || !entry->second.pending || entry->second.pending->ticket != ticket)
        return std::unexpected(PlanningFailure{MapFailure::InvalidCommand, robot});
    const auto& pending = *entry->second.pending;
    if (pending.handed_at) return std::unexpected(PlanningFailure{MapFailure::AlreadyHandedOff, robot});
    if (!inputs_available_ || recovering(robot) || replacement_ || pending.revision != input_revision_ ||
        now < pending.installed_at ||
        now >= pending.expires_at || !protected_by(*state_, *ticket) || !may_move(ticket->command->binding))
        return std::unexpected(PlanningFailure{MapFailure::OutdatedResult, robot});
    if (entry->second.add_attempt && *entry->second.add_attempt != add_attempt)
        return std::unexpected(PlanningFailure{MapFailure::WrongExecution, robot});
    return {};
}

std::optional<dispatch::Handling> MapPlanningContext::settled_command(const dispatch::Ticket& ticket) const {
    if (!ticket || !ticket->command) return {};
    const auto it = robots_.find(ticket->command->next.id.robot_id);
    if (it == robots_.end() || !it->second.settled || it->second.settled->ticket != ticket) return {};
    const auto& report = it->second.settled->report;
    if (const auto* reply = std::get_if<dispatch::RobotReply>(&report))
        return reply->result == dispatch::RobotReply::Result::Rejected
            ? dispatch::Handling::Rejected : dispatch::Handling::Accepted;
    return dispatch::Handling::CancelledBeforeSend;
}

MapResult<> MapPlanningContext::take_command(const dispatch::Ticket& ticket, Milliseconds now,
                                              std::uint32_t add_attempt) {
    if (auto allowed = check_command(ticket, now, add_attempt); !allowed) return allowed;
    const auto entry = robots_.find(ticket->command->next.id.robot_id);
    auto& pending = *entry->second.pending;
    entry->second.add_attempt = add_attempt;
    pending.handed_at = now;
    timeline_.handed(*ticket);
    entry->second.diagnostics.issue = movement::IssueRecord{
        ticket->command_id, ticket->command->next.id.order_id, ticket->command->order_update, now, {}, pending.before_m};
    auto& issue = *entry->second.diagnostics.issue;
    if (ticket->command->previous) issue.before_end = ticket->command->previous_end();
    issue.requested_end = ticket->command->next.base_end;
    pending.after_sequence = entry->second.history.latest()->sequence;
    pending.add_attempt = add_attempt;
    return {};
}

} // namespace fleet_control::planning
