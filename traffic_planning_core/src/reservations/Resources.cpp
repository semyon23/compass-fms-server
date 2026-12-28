#include "reservations/Resources.hpp"

#include <algorithm>

namespace traffic_planning_core::reservations {
namespace {

bool touches_path(const TransportNetwork& graph, const OccupiedArea& area, const Edge& edge) {
    auto from = graph.nodes.at(edge.from).point.position;
    for (const auto& next : edge.shape) {
        if (area.touches({from, next})) return true;
        from = next;
    }
    return area.touches({from, graph.nodes.at(edge.to).point.position});
}

} // namespace

bool valid_station(const TransportNetwork& graph, const std::string& station, const std::string& node) {
    const auto it = graph.stations.find(station);
    if (it == graph.stations.end()) return false;
    const auto& entries = it->second.approaches;
    if (entries.empty()) return station == node;
    return std::ranges::find(entries, node) != entries.end();
}

Resources::Resources(const TransportNetwork& graph, const PlanningSnapshot& snapshot)
    : graph_(graph), snapshot_(snapshot), sections_(graph.lanes.size()) {
    for (std::size_t i = 0; i < graph.sections.size(); ++i) {
        const auto& section = graph.sections[i];
        for (const auto& lane : section.lanes) {
            sections_[lane.lane] = SectionUse{i, lane.forward, section.mode == TrafficMode::Exclusive};
        }
    }
}

ReservationSpace Resources::space(std::size_t visit, const OccupiedArea& area) const {
    ReservationSpace result{visit, area};
    refresh_zones(result);
    return result;
}

void Resources::refresh_zones(ReservationSpace& space) const {
    std::erase_if(space.resources, [](const auto& use) { return std::holds_alternative<ConflictZoneUse>(use); });
    const auto previous = space.resources.size();
    for (const auto& [id, polygon] : snapshot_.conflict_zones) {
        if (space.area.touches(polygon)) space.resources.emplace_back(ConflictZoneUse{id});
    }
    std::ranges::rotate(space.resources, space.resources.begin() + previous);
}

SectionUse Resources::section(const NetworkEdge& edge) const {
    auto use = sections_.at(edge.lane).value();
    use.forward = use.forward == edge.along_lane;
    return use;
}

void Resources::add_lane(ReservationSpace& space, const NetworkEdge& edge) const {
    space.resources.emplace_back(LaneUse{edge.lane});
    space.resources.emplace_back(section(edge));
}

void Resources::add_node(ReservationSpace& space, const ExecutionState& execution, std::size_t visit) const {
    const auto& id = visit == 0 ? execution.origin : graph_.edges.at(execution.edges[visit - 1]).edge.to;
    space.resources.emplace_back(NodeUse{id});
    const auto station = execution.station_visits.find(visit);
    if (station != execution.station_visits.end()) space.resources.emplace_back(StationUse{station->second});
}

ReservationSpace Resources::node(const ExecutionState& execution, std::size_t visit, const OccupiedArea& area) const {
    auto result = space(visit, area);
    add_node(result, execution, visit);
    return result;
}

ReservationSpace Resources::node(const std::string& id, std::size_t visit, const OccupiedArea& area) const {
    auto result = space(visit, area);
    result.resources.emplace_back(NodeUse{id});
    return result;
}

ReservationSpace Resources::lane(const ExecutionState& execution, std::size_t edge, const OccupiedArea& area) const {
    return lane(graph_.edges.at(execution.edges[edge]), edge + 1, area);
}

ReservationSpace Resources::lane(const NetworkEdge& edge, std::size_t visit, const OccupiedArea& area) const {
    auto result = space(visit, area);
    add_lane(result, edge);
    return result;
}

ReservationSpace Resources::current(const ExecutionState& execution, const MotionObservation& sample,
                                    const OccupiedArea& area) const {
    auto result = space(sample.visit, area);
    if (sample.edge_id) add_lane(result, graph_.edges.at(*sample.edge_id));
    // После прохода опорной точки ресурс остаётся занят до полного выхода хвоста.
    // Проверяем отдельные звенья, не замыкая ломаную хордой.
    for (std::size_t i = sample.visit; ; --i) {
        const auto& id = i == 0 ? execution.origin : graph_.edges.at(execution.edges[i - 1]).edge.to;
        if ((i == sample.visit && !sample.edge_id) || area.touches({graph_.nodes.at(id).point.position})) {
            add_node(result, execution, i);
        }
        if (i == 0) break;
        const auto& edge = graph_.edges.at(execution.edges[i - 1]);
        if (!touches_path(graph_, area, edge.edge)) break;
        add_lane(result, edge);
    }
    return result;
}

ReservationSpace Resources::stationary(const RobotState& robot, const OccupiedArea& area) const {
    auto result = space(0, area);
    result.resources.emplace_back(NodeUse{robot.node_id});
    if (robot.stationary->station_id) result.resources.emplace_back(StationUse{*robot.stationary->station_id});
    return result;
}

} // namespace traffic_planning_core::reservations
