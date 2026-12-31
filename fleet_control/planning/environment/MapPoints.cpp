#include "MapFields.hpp"

namespace fleet_control::planning::environment::detail {
namespace {

using traffic::NodeUsage;
using traffic::Permission;
using traffic::StationKind;

NodeUsage usage(const Field& field) {
    const auto value = field.text();
    if (value == "automatic") return NodeUsage::Automatic;
    if (value == "transit") return NodeUsage::Transit;
    if (value == "waypoint") return NodeUsage::Waypoint;
    field.reject();
}

Permission permission(const Field& rules, std::string_view key, NodeUsage type) {
    if (!rules.has(key)) return Permission::Automatic;
    const auto field = rules.member(key);
    const auto value = field.text();
    if (value == "forbidden") return Permission::Forbidden;
    if (value == "allowed") return Permission::Allowed;
    // У Transit отсутствующее поле наследует запрет. Явное automatic недопустимо в v1.
    if (value == "automatic" && type != NodeUsage::Transit) return Permission::Automatic;
    field.reject();
}

traffic::NodeRules node_rules(const Field& rule) {
    rule.require_v1();
    traffic::NodeRules result;
    result.usage = usage(rule.member("usage"));
    result.stop = permission(rule, "plannedStop", result.usage);
    result.destination = permission(rule, "missionDestination", result.usage);
    result.rotation = permission(rule, "rotationInPlace", result.usage);
    if (rule.has("throughTraffic")) {
        const auto field = rule.member("throughTraffic");
        const auto value = field.text();
        if (value != "allowed" && value != "forbidden") field.reject();
        result.through = value == "allowed";
    }
    return result;
}

StationKind station_kind(const Field& point) {
    const auto kind = point.member("kind");
    const auto base = kind.text();
    if (!point.has("compassStation")) {
        if (base == "charge") return StationKind::Charging;
        if (base == "parking") return StationKind::Parking;
        if (base == "loading") return StationKind::Loading;
        if (base == "custom") return StationKind::Custom;
        kind.reject();
    }

    const auto extension = point.member("compassStation");
    extension.require_v1();
    const auto type = extension.member("type");
    const auto name = type.text();
    if (base == "parking" && name == "waiting") return StationKind::Waiting;
    if (base == "parking" && name == "parking") return StationKind::Parking;
    if (base == "charge" && name == "charge") return StationKind::Charging;
    if (base == "loading" && name == "loading") return StationKind::Loading;
    if (base == "loading" && name == "unloading") return StationKind::Unloading;
    if (base == "custom" && (name == "custom" || name == "storage" || name == "conveyor" ||
                             name == "workstation")) return StationKind::Custom;
    type.reject();
}

} // namespace

traffic::Node waypoint(const Field& point, const MapFrame& frame) {
    traffic::Node node{point.member("id").text(), frame.position(point)};
    if (point.has("compassNode")) node.rules = node_rules(point.member("compassNode"));
    // Углы редактора уже заданы в мировой системе координат.
    node.heading = point.optional_number("theta");
    node.heading_tolerance = point.optional_number("allowedDeviationTheta");
    if (point.has("allowedDeviationXY")) {
        const auto ellipse = point.member("allowedDeviationXY");
        node.position_tolerance = traffic::PositionTolerance{
            ellipse.member("a").number(), ellipse.member("b").number(), ellipse.member("theta").number()};
    }
    node.actions = actions(point);
    return node;
}

traffic::Station station(const Field& point, const MapFrame& frame) {
    if (point.has("compassNode")) point.member("compassNode").reject(MapError::UnsupportedFeature);
    traffic::Station result{point.member("id").text(), station_kind(point), frame.position(point)};
    if (point.has("interactionNodeIds")) {
        const auto approaches = point.member("interactionNodeIds");
        for (std::size_t i = 0; i < approaches.count(); ++i)
            result.approaches.push_back(approaches.item(i).text());
    }
    return result;
}

} // namespace fleet_control::planning::environment::detail
