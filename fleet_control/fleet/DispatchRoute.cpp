#include "fleet/DispatchRoute.hpp"

#include "move_tail.hpp"
#include <google/protobuf/util/message_differencer.h>

#include <cmath>
#include <iterator>
#include <numbers>
#include <string_view>
#include <utility>

namespace fleet_control::planning::dispatch::route {
namespace {

namespace traffic = traffic_planning_core;
namespace api = fms::v1;
using google::protobuf::util::MessageDifferencer;

api::RouteNode node(const traffic::Node& point, const std::string& map) {
    api::RouteNode output;
    output.set_node_id(point.id);
    output.set_map_id(map);
    output.set_x(point.position.x);
    output.set_y(point.position.y);
    if (point.heading) output.set_theta(*point.heading);
    if (const auto& tolerance = point.position_tolerance) {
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

template<class Route>
std::expected<void, Issue> append(const traffic::PlanningEnvironment& environment, const Command& command,
                                  std::size_t begin, Route& route) {
    const auto& graph = environment.network();
    for (auto i = begin; i < command.next.edges.size(); ++i) {
        const auto& road = graph.edges.at(command.next.edges[i]).edge;
        const auto& point = graph.nodes.at(road.to).point;
        // На карте есть только тип действия, без параметров и blocking_type.
        if (!road.actions.empty() || !point.actions.empty()) return std::unexpected(Issue::UnsupportedAction);
        *route.add_edges() = edge(road, speed_at(command, i));
        *route.add_nodes() = node(point, environment.id.map_id);
    }
    return {};
}

} // namespace

std::expected<api::MoveStep, Issue> build(const traffic::PlanningEnvironment& environment, const Command& command) {
    api::MoveStep step;
    const auto& origin = environment.network().nodes.at(command.next.origin).point;
    if (!origin.actions.empty()) return std::unexpected(Issue::UnsupportedAction);
    *step.add_nodes() = node(origin, environment.id.map_id);
    if (auto added = append(environment, command, 0, step); !added) return std::unexpected(added.error());
    step.set_released_nodes(command.released_nodes());
    return step;
}

std::expected<void, Issue> check_current(const traffic::PlanningEnvironment& environment, const Command& command,
                                         const api::MoveStep& current) {
    const auto& prior = command.previous->issued;
    if (current.nodes_size() != current.edges_size() + 1 || current.edges_size() != std::ssize(prior.edges) ||
        !current.has_released_nodes() || current.released_nodes() != prior.base_end + 1)
        return std::unexpected(Issue::WrongRoute);
    const auto& graph = environment.network();
    auto id = prior.origin;
    for (int i = 0; i < current.nodes_size(); ++i) {
        const auto found = graph.nodes.find(id);
        if (found == graph.nodes.end()) return std::unexpected(Issue::WrongRoute);
        auto actual = current.nodes(i);
        if (i == current.edges_size()) actual.clear_actions();
        if (!MessageDifferencer::Equals(actual, node(found->second.point, environment.id.map_id)))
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
        // Продление не меняет скорости уже переданного horizon. Перепроверяем только выдаваемую часть.
        if (index < prior.base_end) {
            const auto prior_limit = prior.issued_speed_limits_mps.empty() ? std::optional<double>{}
                                                                           : prior.issued_speed_limits_mps.at(index);
            if (prior_limit != speed)
                return std::unexpected(Issue::ChangedLimit);
        } else if (command.decision == traffic::Decision::Extend && index < command.next.base_end &&
                   speed != speed_at(command, index)) return std::unexpected(Issue::ChangedLimit);
        id = road->second.edge.to;
    }
    return {};
}

std::expected<Replacement, Issue>
replace(const traffic::PlanningEnvironment& environment, const Command& command, const api::MoveStep& current) {
    fms::dispatch::v1::RouteTail tail;
    const auto anchor = static_cast<std::uint32_t>(command.previous_end());
    tail.set_from_index(anchor);
    if (auto added = append(environment, command, anchor, tail); !added) return std::unexpected(added.error());
    const auto& previous = *command.previous;
    const std::string_view order = previous.attempt == 1 ? previous.issued.id.order_id : std::string_view{};
    api::MoveStep checked;
    if (!fms::move_tail::rebuild(current, tail, anchor + 1, command.released_nodes(), order, checked).empty())
        return std::unexpected(Issue::InvalidStep);
    return Replacement{std::move(tail), std::move(checked)};
}

} // namespace fleet_control::planning::dispatch::route
