#include "fleet/DispatchCommands.hpp"

#include "fleet/DispatchRoute.hpp"
#include "fleet/PlanningObservations.hpp"
#include "move_tail.hpp"

#include <algorithm>
#include <iterator>
#include <set>
#include <string>

namespace fleet_control::planning::dispatch {
namespace {

namespace wire = fms::dispatch::v1;
namespace api = fms::v1;
namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;

bool matches(const api::Action& action, const mission::ActionSignature& required) {
    if (required.scope != mission::ActionScope::Node || action.action_type() != required.type) return false;
    return std::ranges::all_of(required.parameter_keys, [&](const auto& key) {
        return std::ranges::any_of(action.parameters(), [&](const auto& parameter) { return parameter.key() == key; });
    });
}

bool valid_actions(const api::RouteNode& goal, const mission::MissionStep& step) {
    auto required = step.required_actions;
    std::size_t load = 0;
    for (const auto& action : goal.actions()) {
        if (action.action_type().empty() || action.blocking_type() == api::BLOCKING_TYPE_UNSPECIFIED) return false;
        const bool operation = !step.load_operations.empty() && fms::move_tail::is_load_action(action.action_type());
        if (operation) {
            if (load == step.load_operations.size()) return false;
            const auto kind = step.load_operations[load++].action;
            if ((kind == mission::LoadAction::Pick) != (action.action_type() == "pick")) return false;
        }
        const auto match = std::ranges::find_if(required, [&](const auto& rule) { return matches(action, rule); });
        if (match != required.end()) required.erase(match);
        else if (!operation) return false;
    }
    return required.empty() && load == step.load_operations.size();
}

bool destination_only(const api::MoveStep& move) {
    if (move.nodes().empty()) return false;
    for (int i = 0; i + 1 < move.nodes_size(); ++i) {
        if (!move.nodes(i).actions().empty()) return false;
    }
    return std::ranges::none_of(move.edges(), [](const auto& edge) { return !edge.actions().empty(); });
}

std::expected<void, Issue> compose(api::Mission& mission, const Command& command, api::MoveStep first) {
    const auto& job = command.binding.mission;
    const auto& steps = job.requirements.steps;
    const auto& execution = command.next.id;
    if ((!mission.mission_id().empty() && mission.mission_id() != job.mission_id) ||
        (!mission.robot_id().empty() && mission.robot_id() != execution.robot_id))
        return std::unexpected(Issue::WrongAssignment);
    mission.set_mission_id(job.mission_id);
    mission.set_robot_id(execution.robot_id);
    if (mission.nodes().empty() && steps.size() == 1) {
        auto* start = mission.add_nodes();
        start->set_id(execution.step_id);
        start->set_name(steps.front().target_id);
        start->mutable_move();
    }
    if (mission.nodes_size() != std::ssize(steps)) return std::unexpected(Issue::InvalidStep);

    auto previous = command.next.origin;
    std::set<std::string> ids;
    for (int i = 0; i < mission.nodes_size(); ++i) {
        auto* item = mission.mutable_nodes(i);
        if (!item->has_move() || !item->parent_id().empty() || item->id().empty() || !ids.insert(item->id()).second)
            return std::unexpected(Issue::InvalidStep);
        auto& move = *item->mutable_move();
        if (i == 0) {
            if (item->id() != execution.step_id) return std::unexpected(Issue::InvalidStep);
            if (!move.nodes().empty()) {
                const auto& goal = move.nodes(move.nodes_size() - 1);
                auto& destination = *first.mutable_nodes(first.nodes_size() - 1);
                if (goal.node_id() != destination.node_id() || !destination_only(move))
                    return std::unexpected(Issue::InvalidStep);
                *destination.mutable_actions() = goal.actions();
            } else if (!move.edges().empty()) return std::unexpected(Issue::InvalidStep);
            move.Swap(&first);
        } else {
            // Следующий шаг не получает разрешения на движение от первого.
            move.set_released_nodes(1);
        }
        if (move.nodes_size() != move.edges_size() + 1 || move.nodes(0).node_id() != previous ||
            !destination_only(move)) return std::unexpected(Issue::InvalidStep);
        for (const auto& node : move.nodes()) {
            if (node.map_id() != execution.environment.map_id) return std::unexpected(Issue::WrongRoute);
        }
        const auto& goal = move.nodes(move.nodes_size() - 1);
        const auto& step = steps.at(i);
        if (!std::ranges::contains(step.arrivals, goal.node_id(), &mission_planning_core::Arrival::node_id))
            return std::unexpected(Issue::WrongAssignment);
        if (!valid_actions(goal, step)) return std::unexpected(Issue::UnsupportedAction);
        previous = goal.node_id();
    }
    return {};
}

const api::MoveStep* running_step(const Command& command, const wire::GetMissionResponse& current,
                                 std::uint32_t expected_add_attempt) {
    const auto& previous = *command.previous;
    const auto& id = previous.issued.id;
    if (current.instance_id() != command.dispatch_instance || !current.has_add_attempt() ||
        current.add_attempt() != expected_add_attempt || current.has_unpublished_revision() ||
        current.mission().mission_id() != previous.mission_id || current.mission().robot_id() != id.robot_id)
        return nullptr;
    auto order = previous.mission_id + "-" + id.step_id;
    if (previous.attempt > 1) order += "-a" + std::to_string(previous.attempt);
    if (id.order_id != order) return nullptr;

    const auto confirmed = snapshots::confirm_move(
        {previous.issued, previous.mission_id, previous.order_update, previous.attempt}, current.status());
    if (!confirmed || *confirmed != previous) return nullptr;
    const api::MoveStep* result = nullptr;
    for (const auto& step : current.mission().nodes()) {
        if (step.id() != id.step_id) continue;
        if (result || !step.has_move()) return nullptr;
        result = &step.move();
    }
    return result;
}

} // namespace

std::expected<PreparedRequest, Issue>
PreparedRequest::start(const Offers& offers, std::string_view robot, wire::AddMissionRequest prototype) {
    const auto it = offers.commands.find(robot);
    if (!offers.environment || it == offers.commands.end() || !it->second || it->second->previous ||
        it->second->decision != traffic::Decision::Start) return std::unexpected(Issue::WrongExecution);
    const auto& command = *it->second;
    auto first = route::build(*offers.environment, command);
    if (!first) return std::unexpected(first.error());
    auto status = compose(*prototype.mutable_mission(), command, std::move(*first));
    if (!status) return std::unexpected(status.error());
    const auto attempt = prototype.attempt();
    auto effective = prototype.mission().nodes(0).move();
    return PreparedRequest{offers, it->second, std::move(prototype), attempt, std::move(effective)};
}

std::expected<PreparedRequest, Issue>
PreparedRequest::update(const Offers& offers, std::string_view robot, const wire::GetMissionResponse& current,
                        std::uint32_t expected_add_attempt) {
    const auto it = offers.commands.find(robot);
    if (!offers.environment || it == offers.commands.end() || !it->second || !it->second->previous)
        return std::unexpected(Issue::WrongExecution);
    const auto& command = *it->second;
    const auto* step = running_step(command, current, expected_add_attempt);
    if (!step) return std::unexpected(Issue::WrongExecution);
    const auto checked = route::check_current(*offers.environment, command, *step);
    if (!checked) return std::unexpected(checked.error());
    const auto& goal = step->nodes(step->nodes_size() - 1);
    if (!valid_actions(goal, command.binding.mission.requirements.steps.front()))
        return std::unexpected(Issue::UnsupportedAction);

    wire::ExtendMissionRequest request;
    request.set_mission_id(command.previous->mission_id);
    request.set_move_node_id(command.next.id.step_id);
    request.set_revision(static_cast<std::uint32_t>(command.next.id.revision));
    request.set_released_nodes(command.released_nodes());
    api::MoveStep effective;
    if (command.decision == traffic::Decision::Reroute) {
        auto tail = route::replace(*offers.environment, command, *step);
        if (!tail) return std::unexpected(tail.error());
        *request.mutable_replace_tail() = std::move(tail->tail);
        effective = std::move(tail->effective);
    } else if (command.decision == traffic::Decision::Extend) {
        effective = *step;
        effective.set_released_nodes(command.released_nodes());
    } else return std::unexpected(Issue::WrongExecution);
    PreparedRequest prepared{offers, it->second, std::move(request), expected_add_attempt, std::move(effective)};
    prepared.started_ = prepared.start_times(current.status());
    return prepared;
}

MapResult<Request> PreparedRequest::take(MapPlanningContext& map, const Ticket& ticket,
                                         snapshots::Milliseconds now) {
    if (!ticket || ticket->command != draft_ || environment_.get() != &map.environment())
        return std::unexpected(PlanningFailure{MapFailure::InvalidCommand});
    // Сначала копируем сообщение. Ошибка выделения памяти не должна израсходовать право передачи.
    auto message = message_;
    if (auto allowed = map.take_command(ticket, now, add_attempt_); !allowed) return std::unexpected(allowed.error());
    sent_ = ticket;
    return message;
}

} // namespace fleet_control::planning::dispatch
