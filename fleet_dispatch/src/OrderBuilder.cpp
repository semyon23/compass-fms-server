#include "../include/OrderBuilder.hpp"
#include "move_tail.hpp"
#include "vda5050.hpp"
#include <google/protobuf/util/json_util.h>
#include <cmath>

namespace {

std::string validate_actions(const google::protobuf::RepeatedPtrField<fms::v1::Action>& actions) {
    for (const auto& action : actions) {
        if (action.action_type().empty()) {
            return "action_type is required";
        }
        if (action.blocking_type() == fms::v1::BLOCKING_TYPE_UNSPECIFIED) {
            return "blocking_type is required for action " + action.action_type();
        }
    }
    return {};
}


vda5050::BlockingType to_vda(fms::v1::BlockingType type) {
    switch (type) {
        case fms::v1::BLOCKING_TYPE_SOFT:   return vda5050::BlockingType::Soft;
        case fms::v1::BLOCKING_TYPE_SINGLE: return vda5050::BlockingType::Single;
        case fms::v1::BLOCKING_TYPE_HARD:   return vda5050::BlockingType::Hard;
        default:                            return vda5050::BlockingType::None;
    }
}

// google.protobuf.Value (любой JSON) → nlohmann::json
nlohmann::json to_json_value(const google::protobuf::Value& value) {
    std::string text;
    (void)google::protobuf::util::MessageToJsonString(value, &text);
    return nlohmann::json::parse(text);
}

// action_id: если control не задал — генерируем из orderId и места действия, например "m1-s1-n2-0"
vda5050::Action to_vda(const fms::v1::Action& action, const std::string& generated_id) {
    vda5050::Action out;
    out.action_type = action.action_type();
    out.action_id = action.action_id().empty() ? generated_id : action.action_id();
    out.blocking_type = to_vda(action.blocking_type());
    if (!action.descriptor_().empty()) {
        out.action_descriptor = action.descriptor_();
    }
    if (!action.parameters().empty()) {
        out.action_parameters.emplace();
        for (const auto& parameter : action.parameters()) {
            out.action_parameters->push_back({parameter.key(), to_json_value(parameter.value())});
        }
    }
    if (action.retriable()) {
        out.retriable = true;
    }
    return out;
}

std::vector<vda5050::Action> to_vda(const google::protobuf::RepeatedPtrField<fms::v1::Action>& actions,
                                    const std::string& id_prefix) {
    std::vector<vda5050::Action> out;
    for (int i = 0; i < actions.size(); ++i) {
        out.push_back(to_vda(actions[i], fms::move_tail::generated_action_id(id_prefix, i)));
    }
    return out;
}

vda5050::Node to_vda(const fms::v1::RouteNode& node, std::uint32_t sequence_id, bool released,
                     const std::string& action_id_prefix) {
    vda5050::NodePosition position;
    position.x = node.x();
    position.y = node.y();
    position.map_id = node.map_id();
    if (node.has_theta()) {
        position.theta = node.theta();
    }
    if (node.has_allowed_deviation_xy()) {
        const auto major = node.allowed_deviation_xy();
        const auto minor = node.has_deviation_minor_axis() ? node.deviation_minor_axis() : major;
        position.allowed_deviation_xy = vda5050::AllowedDeviationXY{major, minor, node.deviation_angle()};
    }
    if (node.has_allowed_deviation_theta()) {
        position.allowed_deviation_theta = node.allowed_deviation_theta();
    }

    vda5050::Node out;
    out.node_id = node.node_id();
    out.sequence_id = sequence_id;
    out.released = released;
    out.node_position = position;
    out.actions = to_vda(node.actions(), action_id_prefix);
    return out;
}

vda5050::Trajectory polyline(const fms::v1::RouteEdge& edge, const fms::v1::RouteNode& from,
                             const fms::v1::RouteNode& to) {
    vda5050::Trajectory result;
    result.degree = 1;
    auto& points = result.control_points;
    points.push_back({from.x(), from.y()});
    for (const auto& point : edge.shape()) points.push_back({point.x(), point.y()});
    points.push_back({to.x(), to.y()});
    auto& knots = result.knot_vector.emplace();
    knots.push_back(0.);
    for (std::size_t i = 0; i < points.size(); ++i)
        knots.push_back(static_cast<double>(i) / static_cast<double>(points.size() - 1));
    knots.push_back(1.);
    return result;
}

vda5050::Edge to_vda(const fms::v1::RouteEdge& edge, const fms::v1::RouteNode& from,
                     const fms::v1::RouteNode& to, std::uint32_t sequence_id, bool released,
                     const std::string& action_id_prefix) {
    vda5050::Edge out;
    out.edge_id = edge.edge_id();
    out.sequence_id = sequence_id;
    out.released = released;
    if (edge.has_maximum_speed()) {
        out.maximum_speed = edge.maximum_speed();
    }
    if (edge.has_orientation()) {
        out.orientation = edge.orientation();
        out.orientation_type = edge.orientation_type() == fms::v1::ORIENTATION_TYPE_GLOBAL
                                   ? vda5050::OrientationType::Global
                                   : vda5050::OrientationType::Tangential;
    }
    if (!edge.shape().empty()) out.trajectory = polyline(edge, from, to);
    if (edge.has_corridor()) {
        const auto& lane = edge.corridor();
        using Reference = vda5050::CorridorReferencePoint;
        out.corridor = vda5050::Corridor{lane.left_width(), lane.right_width(),
                                         lane.contour() ? Reference::Contour : Reference::KinematicCenter};
    }
    if (edge.has_maximum_rotation_speed()) out.maximum_rotation_speed = edge.maximum_rotation_speed();
    if (edge.has_maximum_mobile_robot_height()) out.maximum_mobile_robot_height = edge.maximum_mobile_robot_height();
    if (edge.has_minimum_load_handling_device_height())
        out.minimum_load_handling_device_height = edge.minimum_load_handling_device_height();
    if (edge.has_reach_orientation_before_entering())
        out.reach_orientation_before_entering = edge.reach_orientation_before_entering();
    out.actions = to_vda(edge.actions(), action_id_prefix);
    return out;
}

bool nonnegative(double value) {
    return std::isfinite(value) && value >= 0.;
}

bool valid_geometry(const fms::v1::RouteNode& node) {
    if ((node.has_deviation_minor_axis() || node.has_deviation_angle()) && !node.has_allowed_deviation_xy())
        return false;
    return std::isfinite(node.x()) && std::isfinite(node.y()) && std::isfinite(node.theta()) &&
           nonnegative(node.allowed_deviation_xy()) && nonnegative(node.allowed_deviation_theta()) &&
           nonnegative(node.deviation_minor_axis()) && node.deviation_minor_axis() <= node.allowed_deviation_xy() &&
           std::isfinite(node.deviation_angle());
}

bool valid_geometry(const fms::v1::RouteEdge& edge) {
    for (const auto& point : edge.shape()) {
        if (!std::isfinite(point.x()) || !std::isfinite(point.y())) return false;
    }
    return std::isfinite(edge.orientation()) && nonnegative(edge.maximum_rotation_speed()) &&
           nonnegative(edge.maximum_mobile_robot_height()) && nonnegative(edge.minimum_load_handling_device_height()) &&
           nonnegative(edge.corridor().left_width()) && nonnegative(edge.corridor().right_width()) &&
           (!edge.has_maximum_speed() || (std::isfinite(edge.maximum_speed()) && edge.maximum_speed() > 0.));
}

}  // namespace

std::string_view action_load_id(const fms::v1::Action& action) {
    std::string_view id;
    for (const auto& parameter : action.parameters()) {
        if (parameter.key() != "loadId") continue;
        if (!id.empty() || parameter.value().string_value().empty()) return {};
        id = parameter.value().string_value();
    }
    return id;
}

std::string validate_exchanges(const fms::v1::Mission& mission) {
    for (int i = 0; i < mission.nodes_size(); ++i) {
        const auto& pick = mission.nodes(i);
        for (const auto& node : pick.move().nodes()) {
            bool has_drop = false, has_pick = false;
            for (const auto& action : node.actions()) {
                has_drop |= action.action_type() == "drop";
                has_pick |= action.action_type() == "pick";
            }
            if (has_drop && has_pick) return "exchange requires separate orders";
        }
        if (pick.after_drop_load_id().empty()) continue;
        if (!i || pick.move().nodes_size() != 1 || pick.move().nodes(0).actions_size() != 1)
            return "exchange pick must stay at the drop node";
        const auto& drop = mission.nodes(i - 1);
        if (drop.move().nodes().empty() || drop.on_failure() == fms::v1::FAILURE_ACTION_SKIP ||
            drop.on_failure() == fms::v1::FAILURE_ACTION_RETRY ||
            pick.on_failure() == fms::v1::FAILURE_ACTION_SKIP || pick.on_failure() == fms::v1::FAILURE_ACTION_RETRY)
            return "exchange requires fail on error";
        const auto& from = drop.move().nodes(drop.move().nodes_size() - 1);
        const auto& to = pick.move().nodes(0);
        if (from.node_id() != to.node_id() || from.map_id() != to.map_id() || from.actions_size() != 1)
            return "exchange requires the same approach";
        const auto& a = from.actions(0);
        const auto& b = to.actions(0);
        if (a.action_type() != "drop" || b.action_type() != "pick" ||
            a.blocking_type() != fms::v1::BLOCKING_TYPE_HARD || b.blocking_type() != fms::v1::BLOCKING_TYPE_HARD ||
            a.action_id().empty() || b.action_id().empty() || a.action_id() == b.action_id() ||
            action_load_id(a) != pick.after_drop_load_id() || action_load_id(b).empty() ||
            action_load_id(a) == action_load_id(b)) return "invalid exchange actions";
    }
    return {};
}

std::string validate_move_step(const fms::v1::MoveStep& step) {
    if (step.nodes().empty()) {
        return "move: nodes are empty";
    }
    if (step.edges_size() != step.nodes_size() - 1) {
        return "move: edges must be nodes - 1";
    }
    if (step.has_released_nodes() &&
        (step.released_nodes() < 1 || step.released_nodes() > static_cast<std::uint32_t>(step.nodes_size()))) {
        return "move: released_nodes must be from 1 to the number of nodes";
    }
    for (const auto& node : step.nodes()) {
        if (node.node_id().empty() || node.map_id().empty()) {
            return "move: node_id and map_id are required";
        }
        if (!valid_geometry(node)) return "move: invalid node geometry";
        if (auto error = validate_actions(node.actions()); !error.empty()) {
            return "move: node " + node.node_id() + ": " + error;
        }
    }
    for (const auto& edge : step.edges()) {
        if (edge.edge_id().empty()) {
            return "move: edge_id is required";
        }
        if (!valid_geometry(edge)) return "move: invalid edge geometry";
        if (auto error = validate_actions(edge.actions()); !error.empty()) {
            return "move: edge " + edge.edge_id() + ": " + error;
        }
    }
    return {};
}

std::string validate_action_step(const fms::v1::ActionStep& step) {
    if (step.actions().empty()) {
        return "action: actions are empty";
    }
    return validate_actions(step.actions());
}

std::string prepare_move_tail(const fms::v1::MoveStep& current,
                              const fms::dispatch::v1::RouteTail& tail,
                              std::uint32_t wanted, fms::v1::MoveStep& result,
                              std::string_view order_id) {
    if (auto error = validate_move_step(current); !error.empty()) return error;
    const auto total = static_cast<std::uint32_t>(current.nodes_size());
    const auto released = current.has_released_nodes() ? current.released_nodes() : total;
    fms::v1::MoveStep next;
    if (auto error = fms::move_tail::rebuild(current, tail, released, wanted, order_id, next);
        !error.empty()) return error;
    if (auto error = validate_move_step(next); !error.empty()) return error;
    result.Swap(&next);
    return {};
}

vda5050::Order build_move_order(const std::string& order_id, const fms::v1::MoveStep& step) {
    // Сколько узлов в base. Не задано — весь маршрут.
    int released_count = step.has_released_nodes() ? static_cast<int>(step.released_nodes()) : step.nodes_size();

    vda5050::Order order;
    order.order_id = order_id;
    order.order_update_id = 0;

    for (int i = 0; i < step.nodes_size(); ++i) {
        // узлы: sequenceId 0, 2, 4, ...
        order.nodes.push_back(to_vda(step.nodes(i), 2 * i, i < released_count,
                                     fms::move_tail::node_action_prefix(order_id, i)));
    }
    for (int i = 0; i < step.edges_size(); ++i) {
        // ребро i между узлами i и i+1: sequenceId 1, 3, 5, ...; released, если released его конечный узел
        order.edges.push_back(to_vda(step.edges(i), step.nodes(i), step.nodes(i + 1),
                                     2 * i + 1, i + 1 < released_count,
                                     order_id + "-e" + std::to_string(i)));
    }
    return order;
}

vda5050::Order build_move_update(const std::string& order_id, std::uint32_t order_update_id,
                                 const fms::v1::MoveStep& step, int old_released) {
    // Весь маршрут с новой base, потом отрезать то, что робот уже знает: до stitching-узла
    vda5050::Order update = build_move_order(order_id, step);
    update.order_update_id = order_update_id;
    const int stitch = old_released - 1;
    update.nodes.erase(update.nodes.begin(), update.nodes.begin() + stitch);
    update.edges.erase(update.edges.begin(), update.edges.begin() + stitch);   // ребро i — от узла i
    return update;
}

vda5050::Order build_action_order(const std::string& order_id, const fms::v1::ActionStep& step,
                                  const fms::v1::RobotStatus& robot) {
    // Узел, где робот стоит: его id и текущая поза
    fms::v1::RouteNode here;
    here.set_node_id(robot.last_node_id());
    here.set_x(robot.pose().x());
    here.set_y(robot.pose().y());
    here.set_map_id(robot.pose().map_id());
    *here.mutable_actions() = step.actions();

    vda5050::Order order;
    order.order_id = order_id;
    order.order_update_id = 0;
    order.nodes.push_back(to_vda(here, 0, true, fms::move_tail::node_action_prefix(order_id, 0)));
    return order;
}
