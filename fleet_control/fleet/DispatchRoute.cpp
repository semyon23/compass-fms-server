#include "fleet/DispatchRoute.hpp"

#include "move_tail.hpp"
#include <google/protobuf/util/message_differencer.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>
#include <string_view>
#include <utility>

namespace fleet_control::planning::dispatch::route {
namespace {

namespace traffic = traffic_planning_core;
namespace api = fms::v1;
namespace mission = mission_planning_core;
using google::protobuf::util::MessageDifferencer;

bool matches(const api::Action& action, const mission::ActionSignature& required) {
    if (required.scope != mission::ActionScope::Node || action.action_type() != required.type) return false;
    return std::ranges::all_of(required.parameter_keys, [&](const auto& key) {
        return std::ranges::any_of(action.parameters(), [&](const auto& parameter) { return parameter.key() == key; });
    });
}

bool matches_load(const api::Action& action, const mission::LoadOperation& operation) {
    if ((operation.action == mission::LoadAction::Pick) != (action.action_type() == "pick")) return false;
    const auto& load = operation.load;
    const auto agrees = [&](std::string_view key, const std::string& value, bool required) {
        const auto& fields = action.parameters();
        const auto named = [&](const auto& field) { return field.key() == key; };
        const auto it = std::ranges::find_if(fields, named);
        if (it == fields.end()) return !required;
        return std::ranges::count_if(fields, named) == 1 && !value.empty() && it->value().string_value() == value;
    };
    return agrees("loadId", load.load_id, !load.load_id.empty()) &&
           agrees("loadType", load.load_type, !load.load_type.empty()) &&
           agrees("lhd", load.position.value_or(""), false);
}

api::RouteNode node(const traffic::Node& point, const std::string& map,
                    std::optional<double> start_radius = {}) {
    api::RouteNode output;
    output.set_node_id(point.id);
    output.set_map_id(map);
    output.set_x(point.position.x);
    output.set_y(point.position.y);
    if (point.heading) output.set_theta(*point.heading);
    const auto tolerance = start_radius ? std::optional{point.start_tolerance(*start_radius)} : point.position_tolerance;
    if (tolerance) {
        // VDA задаёт первой большую полуось. Перестановка осей поворачивает её на четверть оборота.
        const bool swap = tolerance->b > tolerance->a;
        output.set_allowed_deviation_xy(swap ? tolerance->b : tolerance->a);
        if (tolerance->b != tolerance->a) output.set_deviation_minor_axis(swap ? tolerance->a : tolerance->b);
        const auto angle = swap ? std::remainder(tolerance->angle + std::numbers::pi / 2., std::numbers::pi)
                                : tolerance->angle;
        if (angle != 0.) output.set_deviation_angle(angle);
    }
    if (point.heading_tolerance) output.set_allowed_deviation_theta(*point.heading_tolerance);
    return output;
}

api::RouteEdge edge(const traffic::Edge& road, std::optional<double> speed) {
    api::RouteEdge output;
    output.set_edge_id(road.id);
    if (speed) output.set_maximum_speed(*speed);
    if (road.heading) {
        output.set_orientation(*road.heading);
        output.set_orientation_type(road.heading_reference == traffic::HeadingReference::Global
            ? api::ORIENTATION_TYPE_GLOBAL : api::ORIENTATION_TYPE_TANGENTIAL);
    }
    if (road.align_before_entry) output.set_reach_orientation_before_entering(true);
    if (road.max_rotation_speed) output.set_maximum_rotation_speed(*road.max_rotation_speed);
    if (road.max_height) output.set_maximum_mobile_robot_height(*road.max_height);
    if (road.min_device_height) output.set_minimum_load_handling_device_height(*road.min_device_height);
    for (const auto& point : road.shape) {
        auto* next = output.add_shape();
        next->set_x(point.x);
        next->set_y(point.y);
    }
    if (const auto& lane = road.corridor) {
        auto* corridor = output.mutable_corridor();
        corridor->set_left_width(lane->left);
        corridor->set_right_width(lane->right);
        corridor->set_contour(lane->reference == traffic::CorridorReference::Contour);
    }
    return output;
}

std::optional<double> speed_at(const Command& command, std::size_t index) {
    if (index < command.next.base_end) return command.next.issued_speed_limits_mps.at(index);
    return command.horizon_limits_mps.at(index - command.next.base_end);
}

template<class Route, class Limit>
std::expected<void, Issue> append(const traffic::PlanningEnvironment& environment, const std::vector<std::string>& edges,
                                  std::size_t begin, Route& route, Limit limit) {
    const auto& graph = environment.network();
    for (auto i = begin; i < edges.size(); ++i) {
        const auto& road = graph.edges.at(edges[i]).edge;
        const auto& point = graph.nodes.at(road.to).point;
        // На карте есть только тип действия, без параметров и blocking_type.
        if (!road.actions.empty() || !point.actions.empty()) return std::unexpected(Issue::UnsupportedAction);
        *route.add_edges() = edge(road, limit(i));
        *route.add_nodes() = node(point, environment.id.map_id);
    }
    return {};
}

} // namespace

bool allowed_attempt(const api::MissionNode& step, std::uint32_t attempt) {
    return attempt == 1 || (attempt > 1 && step.on_failure() == api::FAILURE_ACTION_RETRY &&
                            attempt - 1 <= step.max_retries());
}

bool completed(const api::MoveStep& path, const api::StepStatus& status) {
    if (path.nodes().empty() || status.state() != api::STEP_STATE_COMPLETED || !status.has_move()) return false;
    const auto& progress = status.move();
    const auto& goal = path.nodes(path.nodes_size() - 1);
    if (!std::cmp_equal(progress.total_nodes(), path.nodes_size()) ||
        progress.released_nodes() != progress.total_nodes() || path.released_nodes() != progress.total_nodes() ||
        progress.last_node_index() != progress.total_nodes() - 1 || progress.last_node_id() != goal.node_id() ||
        progress.waiting_for_release() || !progress.update_rejected().empty() ||
        progress.confirmed_revision() != progress.revision() || status.actions_size() != goal.actions_size())
        return false;
    for (int i = 0; i < goal.actions_size(); ++i) {
        const auto& expected = goal.actions(i);
        const auto& done = status.actions(i);
        if (done.status() != api::ACTION_STATUS_FINISHED || done.node_id() != goal.node_id() ||
            done.action_type() != expected.action_type() || done.action_id().empty() ||
            (!expected.action_id().empty() && expected.action_id() != done.action_id())) return false;
    }
    return true;
}

bool consistent_steps(const api::Mission& mission, const api::MissionStatus& status, std::size_t active) {
    if (status.steps_size() != mission.nodes_size() || !std::cmp_less(active, status.steps_size()) ||
        status.has_error()) return false;
    for (int i = 0; i < status.steps_size(); ++i) {
        const auto& item = mission.nodes(i);
        const auto& step = status.steps(i);
        if (item.id() != step.node_id()) return false;
        if (std::cmp_greater(i, active)) {
            const bool cancelled = status.state() == api::MISSION_STATE_CANCELED && step.state() == api::STEP_STATE_CANCELED;
            if (step.attempts() || (step.state() != api::STEP_STATE_PENDING && !cancelled)) return false;
        } else {
            if (!allowed_attempt(item, step.attempts())) return false;
            if (std::cmp_less(i, active) && !completed(item.move(), step)) return false;
        }
    }
    return true;
}

bool valid_chain(const traffic::PlanningEnvironment& environment, const assignment::Binding& binding,
                 const api::Mission& submitted, std::optional<double> start_position_tolerance_m) {
    const auto& steps = binding.mission.requirements.steps;
    if (steps.empty() || submitted.nodes_size() != std::ssize(steps) ||
        submitted.mission_id() != binding.mission.mission_id ||
        submitted.robot_id() != binding.assignment.candidate.robot_id) return false;
    std::string previous;
    for (int i = 0; i < submitted.nodes_size(); ++i) {
        const auto& item = submitted.nodes(i);
        const auto& move = item.move();
        if (item.id() != assignment::Step{static_cast<std::size_t>(i)}.id() ||
            !item.parent_id().empty() || !item.has_move() || move.nodes().empty() ||
            move.nodes_size() != move.edges_size() + 1 || !move.has_released_nodes() ||
            move.released_nodes() == 0 || std::cmp_greater(move.released_nodes(), move.nodes_size()) ||
            (i && move.nodes(0).node_id() != previous) ||
            (std::cmp_greater(i, binding.step.index) && move.released_nodes() != 1)) return false;
        const auto& goal = move.nodes(move.nodes_size() - 1);
        const auto& stop = steps.at(i);
        if (stop.continues_visit != !item.after_drop_load_id().empty()) return false;
        if (stop.continues_visit && (!i || move.nodes_size() != 1 ||
            steps[i - 1].load_operations.size() != 1 ||
            steps[i - 1].load_operations.front().load.load_id != item.after_drop_load_id())) return false;
        if ((!i && goal.node_id() != binding.assignment.candidate.arrival_node_id) ||
            !std::ranges::contains(stop.arrivals, goal.node_id(), &mission::Arrival::node_id) ||
            !std::ranges::contains(environment.network().destinations(stop.target_id), goal.node_id()) ||
            !valid_actions(goal, stop)) return false;

        traffic::ExecutionState proposed;
        proposed.start_position_tolerance_m = start_position_tolerance_m;
        proposed.origin = move.nodes(0).node_id();
        proposed.base_end = move.released_nodes() - 1;
        for (const auto& road : move.edges()) {
            proposed.edges.push_back(road.edge_id());
            if (proposed.edges.size() <= proposed.base_end) {
                if (!road.has_maximum_speed()) return false;
                proposed.issued_speed_limits_mps.emplace_back(road.maximum_speed());
            }
        }
        if (!check_recorded(environment, proposed, move)) return false;
        previous = goal.node_id();
    }
    return true;
}

bool valid_actions(const api::RouteNode& goal, const mission::MissionStep& step) {
    auto required = step.required_actions;
    std::size_t load = 0;
    for (const auto& action : goal.actions()) {
        if (action.action_type().empty() || action.blocking_type() == api::BLOCKING_TYPE_UNSPECIFIED) return false;
        const bool operation = !step.load_operations.empty() && fms::move_tail::is_load_action(action.action_type());
        if (operation) {
            if (load == step.load_operations.size()) return false;
            if (!matches_load(action, step.load_operations[load++])) return false;
        }
        const auto match = std::ranges::find_if(required, [&](const auto& rule) { return matches(action, rule); });
        if (match != required.end()) required.erase(match);
        else if (!operation) return false;
    }
    return required.empty() && load == step.load_operations.size();
}

std::expected<api::MoveStep, Issue> future(const traffic::PlanningEnvironment& environment,
                                            const assignment::Leg& leg, std::optional<double> start_position_tolerance_m) {
    if (leg.limits_mps.size() != leg.edges.size()) return std::unexpected(Issue::MissingSpeed);
    api::MoveStep step;
    const auto& origin = environment.network().nodes.at(leg.origin).point;
    if (!origin.actions.empty()) return std::unexpected(Issue::UnsupportedAction);
    *step.add_nodes() = node(origin, environment.id.map_id, start_position_tolerance_m);
    const auto added = append(environment, leg.edges, 0, step, [&](auto index) { return leg.limits_mps[index]; });
    if (!added) return std::unexpected(added.error());
    step.set_released_nodes(1);
    return step;
}

std::expected<api::MoveStep, Issue> build(const traffic::PlanningEnvironment& environment, const Command& command) {
    api::MoveStep step;
    const auto& origin = environment.network().nodes.at(command.next.origin).point;
    if (!origin.actions.empty()) return std::unexpected(Issue::UnsupportedAction);
    *step.add_nodes() = node(origin, environment.id.map_id, command.next.start_position_tolerance_m);
    const auto added = append(environment, command.next.edges, 0, step, [&](auto i) { return speed_at(command, i); });
    if (!added) return std::unexpected(added.error());
    step.set_released_nodes(command.released_nodes());
    return step;
}

std::expected<void, Issue> check_current(const traffic::PlanningEnvironment& environment, const Command& command,
                                         const api::MoveStep& current) {
    const auto& prior = command.previous->issued;
    if (auto result = check_recorded(environment, prior, current); !result) return result;
    if (command.decision != traffic::Decision::Extend) return {};
    // У обычного продления неизменны и ограничения скорости уже переданного horizon.
    if (command.next.base_end > prior.edges.size()) return std::unexpected(Issue::WrongRoute);
    for (auto index = prior.base_end; index < command.next.base_end; ++index) {
        const auto& sent = current.edges(static_cast<int>(index));
        const auto speed = sent.has_maximum_speed() ? std::optional{sent.maximum_speed()} : std::nullopt;
        if (speed != speed_at(command, index)) return std::unexpected(Issue::ChangedLimit);
    }
    return {};
}

std::expected<void, Issue> check_recorded(const traffic::PlanningEnvironment& environment,
                                          const traffic::ExecutionState& prior, const api::MoveStep& current) {
    if ((!prior.issued_speed_limits_mps.empty() && prior.issued_speed_limits_mps.size() != prior.base_end) ||
        current.nodes_size() != current.edges_size() + 1 || current.edges_size() != std::ssize(prior.edges) ||
        !current.has_released_nodes() || current.released_nodes() != prior.base_end + 1)
        return std::unexpected(Issue::WrongRoute);
    const auto& graph = environment.network();
    auto id = prior.origin;
    for (int i = 0; i < current.nodes_size(); ++i) {
        const auto found = graph.nodes.find(id);
        if (found == graph.nodes.end()) return std::unexpected(Issue::WrongRoute);
        auto actual = current.nodes(i);
        if (i == current.edges_size()) actual.clear_actions();
        const auto start_radius = i == 0 ? prior.start_position_tolerance_m : std::nullopt;
        if (!MessageDifferencer::Equals(actual, node(found->second.point, environment.id.map_id, start_radius)))
            return std::unexpected(Issue::WrongRoute);
        if (i == current.edges_size()) break;

        const auto index = static_cast<std::size_t>(i);
        const auto road = graph.edges.find(prior.edges[index]);
        if (road == graph.edges.end() || road->second.edge.from != id) return std::unexpected(Issue::WrongRoute);
        const auto& sent = current.edges(i);
        std::optional<double> speed;
        if (sent.has_maximum_speed()) speed = sent.maximum_speed();
        if (speed && (!std::isfinite(*speed) || *speed <= 0.)) return std::unexpected(Issue::ChangedLimit);
        if (!MessageDifferencer::Equals(sent, edge(road->second.edge, speed))) return std::unexpected(Issue::WrongRoute);
        if (index < prior.base_end) {
            const auto prior_limit = prior.issued_speed_limits_mps.empty() ? std::optional<double>{}
                                                                           : prior.issued_speed_limits_mps.at(index);
            if (prior_limit != speed)
                return std::unexpected(Issue::ChangedLimit);
        }
        id = road->second.edge.to;
    }
    return {};
}

std::expected<Replacement, Issue>
replace(const traffic::PlanningEnvironment& environment, const Command& command, const api::MoveStep& current) {
    fms::dispatch::v1::RouteTail tail;
    const auto anchor = static_cast<std::uint32_t>(command.previous_end());
    tail.set_from_index(anchor);
    const auto added = append(environment, command.next.edges, anchor, tail, [&](auto i) { return speed_at(command, i); });
    if (!added) return std::unexpected(added.error());
    const auto& previous = *command.previous;
    const std::string_view order = previous.attempt == 1 ? previous.issued.id.order_id : std::string_view{};
    api::MoveStep checked;
    if (!fms::move_tail::rebuild(current, tail, anchor + 1, command.released_nodes(), order, checked).empty())
        return std::unexpected(Issue::InvalidStep);
    return Replacement{std::move(tail), std::move(checked)};
}

} // namespace fleet_control::planning::dispatch::route
