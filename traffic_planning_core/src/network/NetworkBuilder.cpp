#include "NetworkBuilder.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace traffic_planning_core::network {
namespace {

bool finite(Point point) {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

bool nonnegative(double value) {
    return std::isfinite(value) && value >= 0;
}

bool valid_id(const std::string& id, bool duplicate, NetworkIssues& issues) {
    if (!id.empty() && !duplicate) return true;
    issues.push_back({id.empty() ? NetworkError::MissingId : NetworkError::DuplicateId, id});
    return false;
}

bool known_permission(Permission value) {
    return value == Permission::Automatic || value == Permission::Allowed || value == Permission::Forbidden;
}

bool known_rules(const NodeRules& rules) {
    return (rules.usage == NodeUsage::Automatic || rules.usage == NodeUsage::Transit ||
            rules.usage == NodeUsage::Waypoint) &&
           known_permission(rules.stop) && known_permission(rules.destination) &&
           known_permission(rules.rotation) && known_permission(rules.u_turn);
}

void validate_node(const Node& node, NetworkIssues& issues) {
    const auto& tolerance = node.position_tolerance;
    if (!known_rules(node.rules) || !finite(node.position) || (node.heading && !std::isfinite(*node.heading)) ||
        (node.heading_tolerance && !nonnegative(*node.heading_tolerance)) ||
        (tolerance && (!nonnegative(tolerance->a) || !nonnegative(tolerance->b) ||
                       !std::isfinite(tolerance->angle)))) {
        issues.push_back({NetworkError::InvalidNode, node.id});
    }

    const auto& rules = node.rules;
    const bool transit = rules.usage == NodeUsage::Transit;
    if ((transit && rules.stop == Permission::Allowed) ||
        ((transit || rules.stop == Permission::Forbidden) &&
         (rules.destination == Permission::Allowed || rules.rotation == Permission::Allowed ||
          rules.u_turn == Permission::Allowed || !rules.through))) {
        issues.push_back({NetworkError::ConflictingRules, node.id});
    }
    if (transit && !node.actions.empty()) issues.push_back({NetworkError::TransitAction, node.id});
}

bool known_station(StationKind kind) {
    switch (kind) {
    case StationKind::Parking:
    case StationKind::Waiting:
    case StationKind::Charging:
    case StationKind::Loading:
    case StationKind::Unloading:
    case StationKind::Custom:
        return true;
    }
    return false;
}

void add_stations(TransportNetwork& graph, NetworkDefinition& input, NetworkIssues& issues) {
    std::set<std::string> endpoints;
    for (const auto& edge : input.edges) {
        endpoints.insert(edge.from);
        endpoints.insert(edge.to);
    }
    for (auto& station : input.stations) {
        const auto id = station.id;
        if (!valid_id(id, graph.nodes.contains(id) || graph.stations.contains(id), issues)) continue;
        const bool direct = endpoints.contains(id);
        if (!known_station(station.kind) || !finite(station.position) || (!direct && station.approaches.empty())) {
            issues.push_back({NetworkError::InvalidStation, id});
        }
        std::set<std::string> seen;
        for (const auto& approach : station.approaches) {
            const auto node = graph.nodes.find(approach);
            if (node == graph.nodes.end() || graph.stations.contains(approach)) {
                issues.push_back({NetworkError::UnknownApproach, id, approach});
            } else if (!node->second.allows_stop()) {
                issues.push_back({NetworkError::ForbiddenApproach, id, approach});
            }
            if (!seen.insert(approach).second) issues.push_back({NetworkError::DuplicateId, id, approach});
        }
        // Станция с собственными рёбрами адресуется напрямую. Остальные существуют
        // только как цели с подходами, без фиктивных рёбер к центру станции.
        if (direct) graph.nodes.emplace(id, NetworkNode{Node{id, station.position}});
        graph.stations.emplace(id, std::move(station));
    }
}

bool valid_attributes(const Edge& edge) {
    const auto& corridor = edge.corridor;
    if (edge.heading_reference != HeadingReference::Global &&
        edge.heading_reference != HeadingReference::Tangential) return false;
    if (corridor && corridor->reference != CorridorReference::Center &&
        corridor->reference != CorridorReference::Contour) return false;
    return nonnegative(edge.cost) && (!edge.max_speed || nonnegative(*edge.max_speed)) &&
           (!edge.max_rotation_speed || nonnegative(*edge.max_rotation_speed)) &&
           (!edge.heading || std::isfinite(*edge.heading)) &&
           (!edge.max_height || nonnegative(*edge.max_height)) &&
           (!edge.min_device_height || nonnegative(*edge.min_device_height)) &&
           (!edge.passage_id || !edge.passage_id->empty()) &&
           (!corridor || (nonnegative(corridor->left) && nonnegative(corridor->right)));
}

double polyline_length(Point previous, const std::vector<Point>& intermediate, Point end) {
    double length = 0;
    for (const Point next : intermediate) {
        if (!finite(next) || next == previous) return 0;
        length += std::hypot(next.x - previous.x, next.y - previous.y);
        previous = next;
    }
    if (end == previous) return 0;
    return length + std::hypot(end.x - previous.x, end.y - previous.y);
}

void add_edges(TransportNetwork& graph, std::vector<Edge>& edges, NetworkIssues& issues) {
    std::set<std::string> ids;
    for (auto& edge : edges) {
        const auto id = edge.id;
        if (!valid_id(id, !ids.insert(id).second, issues)) continue;
        const auto from = graph.nodes.find(edge.from);
        const auto to = graph.nodes.find(edge.to);
        if (from == graph.nodes.end() || to == graph.nodes.end()) {
            if (from == graph.nodes.end()) issues.push_back({NetworkError::UnknownEndpoint, id, edge.from});
            if (to == graph.nodes.end()) issues.push_back({NetworkError::UnknownEndpoint, id, edge.to});
            continue;
        }
        if (from == to) {
            issues.push_back({NetworkError::SelfLoop, id});
            continue;
        }
        if (!valid_attributes(edge)) {
            issues.push_back({NetworkError::InvalidEdge, id});
            continue;
        }
        const double length = polyline_length(from->second.point.position, edge.shape, to->second.point.position);
        if (!std::isfinite(length) || length <= 0) {
            issues.push_back({NetworkError::InvalidShape, id});
            continue;
        }
        from->second.neighbours.insert(edge.to);
        to->second.neighbours.insert(edge.from);
        if (!edge.max_speed || *edge.max_speed > 0) {
            from->second.outgoing.push_back(id);
            to->second.incoming.push_back(id);
        }
        graph.edges.emplace(id, NetworkEdge{std::move(edge), length});
    }
}

void link_transit_edges(TransportNetwork& graph, NetworkIssues& issues) {
    for (const auto& [id, node] : graph.nodes) {
        if (node.point.rules.usage != NodeUsage::Transit) continue;
        if (node.neighbours.size() > 2) issues.push_back({NetworkError::TransitBranch, id});
        if (node.incoming.empty()) issues.push_back({NetworkError::TransitDeadEnd, id});
        for (const auto& entry : node.incoming) {
            auto& incoming = graph.edges.at(entry);
            for (const auto& exit : node.outgoing) {
                if (graph.edges.at(exit).edge.to == incoming.edge.from) continue;
                if (incoming.next_in_transit) {
                    if (node.neighbours.size() <= 2) issues.push_back({NetworkError::TransitBranch, id, entry});
                    break;
                }
                incoming.next_in_transit = exit;
            }
            if (!incoming.next_in_transit) issues.push_back({NetworkError::TransitDeadEnd, id, entry});
        }
    }
}

} // namespace

std::expected<TransportNetwork, NetworkIssues> build(NetworkDefinition input) {
    TransportNetwork graph;
    NetworkIssues issues;
    for (auto& node : input.nodes) {
        const auto id = node.id;
        if (!valid_id(id, graph.nodes.contains(id), issues)) continue;
        validate_node(node, issues);
        graph.nodes.emplace(id, NetworkNode{std::move(node)});
    }
    add_stations(graph, input, issues);
    if (graph.nodes.empty()) issues.push_back({NetworkError::EmptyNetwork, {}});
    add_edges(graph, input.edges, issues);
    link_transit_edges(graph, issues);
    for (auto& zone : input.zones) {
        const auto id = zone.id;
        if (!valid_id(id, graph.zones.contains(id), issues)) continue;
        if (!valid_zone(zone)) issues.push_back({NetworkError::InvalidZone, id});
        graph.zones.emplace(id, std::move(zone));
    }
    if (!issues.empty()) return std::unexpected(std::move(issues));
    apply_static_zones(graph);
    build_topology(graph, input.sections, issues);
    if (!issues.empty()) return std::unexpected(std::move(issues));
    return graph;
}

} // namespace traffic_planning_core::network
