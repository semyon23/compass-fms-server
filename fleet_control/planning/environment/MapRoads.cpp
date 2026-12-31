#include "MapFields.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fleet_control::planning::environment::detail {
namespace {

traffic::EdgeCorridor corridor(const Field& field) {
    if (field.has("releaseRequired") && field.member("releaseRequired").flag())
        field.member("releaseRequired").reject(MapError::UnsupportedFeature);
    traffic::EdgeCorridor result{field.member("leftWidth").number(), field.member("rightWidth").number()};
    if (field.has("corridorReferencePoint")) {
        const auto reference = field.member("corridorReferencePoint");
        const auto value = reference.text();
        if (value == "CONTOUR") result.reference = traffic::CorridorReference::Contour;
        else if (value != "KINEMATIC_CENTER") reference.reject();
    }
    return result;
}

traffic::HeadingReference heading_reference(const Field& edge) {
    if (!edge.has("orientationType")) return traffic::HeadingReference::Tangential;
    const auto type = edge.member("orientationType");
    const auto name = type.text();
    if (name == "TANGENTIAL") return traffic::HeadingReference::Tangential;
    if (name == "GLOBAL") return traffic::HeadingReference::Global;
    type.reject();
}

void check_linear_knots(const Field& knots, std::size_t points) {
    if (knots.count() != points + 2 || knots.item(0).number() != 0. || knots.item(1).number() != 0. ||
        knots.item(points).number() != 1. || knots.item(points + 1).number() != 1.) knots.reject();
    for (std::size_t i = 2; i <= points; ++i) {
        if (knots.item(i).number() <= knots.item(i - 1).number()) knots.item(i).reject();
    }
}

traffic::Point control_point(const Field& point) {
    if (point.has("weight") && point.member("weight").number() <= 0.) point.member("weight").reject();
    return {point.member("x").number(), point.member("y").number()};
}

bool same_position(traffic::Point a, traffic::Point b) {
    // Учитываем только округление вычислений при переходе из пикселей в метры.
    const double scale = std::max({1., std::abs(a.x), std::abs(a.y), std::abs(b.x), std::abs(b.y)});
    return std::hypot(a.x - b.x, a.y - b.y) <= 16 * std::numeric_limits<double>::epsilon() * scale;
}

std::vector<traffic::Point> polyline(const Field& trajectory, traffic::Point start, traffic::Point end) {
    // У кривой более высокой степени ломаная контрольных точек не совпадает с траекторией.
    if (trajectory.has("degree")) {
        const auto degree = trajectory.member("degree");
        if (!degree.value.is_number_integer() || degree.number() < 1.) degree.reject();
        if (degree.value != 1) degree.reject(MapError::UnsupportedFeature);
    }
    const auto points = trajectory.member("controlPoints");
    const auto count = points.count();
    if (count < 2) points.reject();
    if (trajectory.has("knotVector")) check_linear_knots(trajectory.member("knotVector"), count);
    if (!same_position(control_point(points.item(0)), start)) points.item(0).reject();
    if (!same_position(control_point(points.item(count - 1)), end)) points.item(count - 1).reject();
    std::vector<traffic::Point> shape;
    for (std::size_t i = 1; i + 1 < count; ++i) shape.push_back(control_point(points.item(i)));
    return shape;
}

} // namespace

traffic::Edge road(const Field& edge, const std::map<std::string, traffic::Point>& positions) {
    traffic::Edge result{edge.member("id").text(), edge.member("from").text(), edge.member("to").text()};
    if (edge.has("trajectory")) {
        if (!positions.contains(result.from)) edge.member("from").reject();
        if (!positions.contains(result.to)) edge.member("to").reject();
        result.shape = polyline(edge.member("trajectory"), positions.at(result.from), positions.at(result.to));
    }
    if (edge.has("passageId")) result.passage_id = edge.member("passageId").text();
    // В схеме редактора пропущенный maxSpeed означает 1 м/с, явный ноль закрывает направление.
    result.max_speed = edge.optional_number("maxSpeed").value_or(1.);
    result.cost = std::max(0., edge.optional_number("cost").value_or(0.));
    result.heading = edge.optional_number("orientation");
    result.heading_reference = heading_reference(edge);
    if (edge.has("reachOrientationBeforeEntering"))
        result.align_before_entry = edge.member("reachOrientationBeforeEntering").flag();
    result.max_rotation_speed = edge.optional_number("maximumRotationSpeed");
    result.max_height = edge.optional_number("maximumMobileRobotHeight");
    result.min_device_height = edge.optional_number("minimumLoadHandlingDeviceHeight");
    if (edge.has("corridor")) result.corridor = corridor(edge.member("corridor"));
    result.actions = actions(edge);
    return result;
}

traffic::Zone zone(const Field& area, const MapFrame& frame) {
    traffic::Zone result;
    result.id = area.member("id").text();
    const auto type = area.member("type");
    const auto name = type.text();
    if (name == "BLOCKED") result.kind = traffic::ZoneKind::Blocked;
    else if (name == "SPEED_LIMIT") result.kind = traffic::ZoneKind::SpeedLimit;
    else type.reject(MapError::UnsupportedFeature);
    result.max_speed = area.optional_number("maximumSpeed");
    const auto vertices = area.member("vertices");
    for (std::size_t i = 0; i < vertices.count(); ++i)
        result.vertices.push_back(frame.position(vertices.item(i)));
    return result;
}

} // namespace fleet_control::planning::environment::detail
