#include "planning/service/Space.hpp"
#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace fleet_control::planning::service {
namespace {
namespace traffic = traffic_planning_core;
using Region = traffic::ReservationSpace;

bool intersects(const Region& a, const Region& b) {
    return a.area.overlaps(b.area, std::max(a.minimum_gap_m, b.minimum_gap_m)) ||
           std::ranges::any_of(a.resources, [&](const auto& use) { return std::ranges::contains(b.resources, use); });
}

bool blocks_exit(const Region& stop, const std::vector<traffic::RequiredExit>& exits, const std::string& robot) {
    return std::ranges::any_of(exits, [&](const auto& exit) {
        return exit.robot_id != robot && (exit.area.empty() ||
               stop.area.overlaps(exit.area, std::max(exit.minimum_gap_m, stop.minimum_gap_m)));
    });
}

bool blocks_any(const Region& stop, const Claims& claims) {
    return std::ranges::any_of(claims, [&](const auto& claim) { return intersects(stop, claim.second.stop); });
}

// Проверяем место для выезда до следующего узла остановки, включая промежуточные точки поворота.
std::optional<Region> departure(const traffic::TransportNetwork& graph, const traffic::Footprint& footprint,
                                const traffic::Transition& transition, const traffic::GeometryState& geometry, double gap) {
    Region exit;
    exit.minimum_gap_m = gap;
    auto previous = graph.nodes.at(transition.from).point.position;
    std::optional<double> course;
    for (const auto& edge_id : transition.edges) {
        const auto& road = graph.edges.at(edge_id);
        const auto& target = graph.nodes.at(road.edge.to);
        if (road.zone_speed_limit == 0. || road.edge.max_speed == 0.) return {};
        if (road.edge.min_device_height &&
            (!geometry.device_height_m || *geometry.device_height_m < *road.edge.min_device_height)) return {};
        if (road.edge.max_height && (!footprint.height_m() || *footprint.height_m() > *road.edge.max_height)) return {};
        exit.minimum_gap_m = std::max(exit.minimum_gap_m, target.minimum_gap_m);
        exit.resources.push_back(traffic::LaneUse{road.lane});
        auto points = road.edge.shape;
        points.push_back(target.point.position);
        for (auto point : points) {
            const auto tangent = std::atan2(point.y - previous.y, point.x - previous.x);
            const auto heading = road.edge.heading && road.edge.heading_reference == traffic::HeadingReference::Global
                               ? *road.edge.heading : tangent + road.edge.heading.value_or(0.);
            if (course && *course != heading) {
                const auto angle = std::remainder(heading - *course, 2. * std::numbers::pi);
                auto turn = traffic::sweep(footprint, {{previous, *course}, previous, angle});
                if (!turn) return {};
                exit.area.append(std::move(*turn));
            }
            course = heading;
            auto area = traffic::sweep(footprint, {{previous, heading}, point, 0.});
            if (!area) return {};
            exit.area.append(std::move(*area));
            previous = point;
        }
    }
    if (exit.area.empty()) return {};
    exit.resources.push_back(traffic::NodeUse{transition.to});
    return exit;
}

} // namespace

bool overlaps_stop(const Space& place, const Region& actual) {
    return intersects(place.stop, actual);
}

bool fits(const Space& place, const Claims& claims) {
    if (blocks_any(place.stop, claims) || !std::ranges::any_of(place.exits, [&](const auto& exit) {
        return !blocks_any(exit, claims);
    })) return false;
    // Несколько разных новых мест вместе не должны закрыть последний выезд.
    for (const auto& [id, existing] : claims) {
        if (!std::ranges::any_of(existing.exits, [&](const auto& exit) {
            return !intersects(place.stop, exit) && std::ranges::none_of(claims, [&](const auto& other) {
                return other.first != id && intersects(other.second.stop, exit);
            });
        })) return false;
    }
    return true;
}

bool available(const Space& place, const std::string& robot, const traffic::PlanningState& state) {
    if (place.stop.area.empty() || !state.unreconciled.empty() || !state.connection_losses.empty() ||
        state.reservations.blocker(robot, place.stop) || blocks_exit(place.stop, state.returns, robot)) return false;
    return std::ranges::any_of(place.exits, [&](const auto& exit) {
        return !state.reservations.blocker(robot, exit);
    });
}

std::optional<Space> reserved_space(const Frame& frame, const std::string& id, const std::string& station,
                                    const std::string& arrival) {
    const auto& work = *frame.source;
    const auto& graph = work.environment->network();
    const auto& robots = work.inputs.traffic.robots;
    const auto robot = std::ranges::find(robots, id, &traffic::RobotState::robot_id);
    if (robot == robots.end() || !robot->geometry || !graph.nodes.contains(arrival) ||
        !std::ranges::contains(graph.destinations(station), arrival)) return {};
    const auto& node = graph.nodes.at(arrival);
    const auto profile = work.environment->profiles().find(robot->geometry->profile_id);
    if (profile == work.environment->profiles().end() || !node.allows_destination()) return {};
    auto shape = traffic::make_footprint(profile->second, *robot->geometry);
    if (!shape) return {};
    // Курс прибытия до поиска неизвестен. Для резерва цели берём огибающую всех ориентаций.
    const auto position = node.point.position;
    auto area = traffic::sweep(*shape, {{position, 0.}, position, 2. * std::numbers::pi});
    if (!area) return {};
    const auto gap = std::max(frame.settings.minimum_robot_gap_m, node.minimum_gap_m);
    Space place{{0, std::move(*area).with_position_error(frame.settings.idle_tolerance_m.value_or(0.)),
                 {traffic::StationUse{station}}, gap}, {}};
    // В свободном State может быть известен только узел, без идентификатора станции.
    for (const auto& approach : graph.destinations(station))
        place.stop.resources.push_back(traffic::NodeUse{approach});
    if (graph.obstructs_crossing(node, place.stop.area)) return {};
    for (const auto index : node.outgoing_transitions) {
        auto exit = departure(graph, *shape, graph.transitions.at(index), *robot->geometry, gap);
        if (exit) place.exits.push_back(std::move(*exit));
    }
    return place;
}

std::optional<Space> inspect(const Frame& frame, const std::string& id, const std::string& station,
                             const std::string& arrival, const Claims& claims) {
    const auto& work = *frame.source;
    const auto& robots = work.inputs.traffic.robots;
    const auto robot = std::ranges::find(robots, id, &traffic::RobotState::robot_id);
    if (robot == robots.end() || !robot->stationary || robot->node_id == arrival) return {};
    auto place = reserved_space(frame, id, station, arrival);
    if (!place || blocks_any(place->stop, claims) || blocks_exit(place->stop, work.inputs.traffic.required_exits, id))
        return {};
    for (const auto& occupied : frame.occupied)
        if (intersects(place->stop, occupied)) return {};
    for (const auto& request : frame.clearances)
        if (request.blocker == id && intersects(place->stop, request.required)) return {};
    std::erase_if(place->exits, [&](const auto& exit) {
        return blocks_any(exit, claims) || work.prior->reservations.blocker(id, exit);
    });
    if (!available(*place, id, *work.prior) || !fits(*place, claims)) return {};
    return place;
}

} // namespace fleet_control::planning::service
