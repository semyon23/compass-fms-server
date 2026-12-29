#include "routing/Junctions.hpp"
#include "routing/RouteSearch.hpp"
#include "geometry/Polygon.hpp"
#include "network/NetworkBuilder.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace traffic_planning_core::routing {
namespace {

// Сохраняем только проверенный манёвр целиком, вместе с дугой и вращением на входе.
std::optional<double> add_passage(const SearchSpace& space, std::size_t index, double heading,
                                  CrossingPath& path) {
    const auto& transition = space.graph.transitions[index];
    auto travel = space.traverse(transition.from, transition.edges, heading);
    if (!travel) return {};
    for (auto& edge : travel->geometry->edges) path.swept.append(std::move(edge));
    return travel->heading_rad;
}

void add_passages(const SearchSpace& space, std::span<CrossingPath> paths) {
    const auto& graph = space.graph;
    std::map<std::string, std::set<double>> arrivals;
    for (std::size_t i = 0; i < graph.transitions.size(); ++i) {
        const auto& transition = graph.transitions[i];
        const auto& source = graph.nodes.at(transition.from).point;
        const auto& first = graph.edges.at(transition.edges.front()).edge;
        const auto heading = source.heading.value_or(entry_heading(graph, first));
        if (const auto arrival = add_passage(space, i, heading, paths[i])) {
            arrivals[transition.to].insert(*arrival);
        }
    }
    if (!space.footprint->can_rotate_in_place()) return;
    for (const auto& [id, headings] : arrivals) {
        const auto& node = graph.nodes.at(id);
        if (!node.point.rules.through || !node.allows_rotation() || node.point.heading) continue;
        for (const auto index : node.outgoing_transitions) {
            const auto& link = graph.transitions[index];
            const auto direction = entry_heading(graph, graph.edges.at(link.edges.front()).edge);
            for (const auto heading : headings) {
                if (std::abs(std::remainder(heading - direction, 2 * std::numbers::pi)) < 1e-12) continue;
                add_passage(space, index, heading, paths[index]);
            }
        }
    }
}

struct Approach {
    std::set<double> directions;
    std::set<std::size_t> sections;
    bool incoming{};
    bool outgoing{};
};

double arm_direction(const TransportNetwork& graph, const Edge& edge, const std::string& end) {
    const auto here = graph.nodes.at(end).point.position;
    const bool source = end == edge.from;
    const auto next = edge.shape.empty() ? graph.nodes.at(source ? edge.to : edge.from).point.position
                                         : (source ? edge.shape.front() : edge.shape.back());
    return std::atan2(next.y - here.y, next.x - here.x);
}

struct Bounds {
    std::size_t index;
    Projection x;
    Projection y;
    std::size_t section;
};

using Approaches = std::map<std::string, Approach>;

std::vector<Bounds> catalogue(const TransportNetwork& graph, Approaches& approaches) {
    std::vector<std::size_t> section(graph.lanes.size());
    for (std::size_t i = 0; i < graph.sections.size(); ++i) {
        for (const auto& use : graph.sections[i].lanes) section[use.lane] = i;
    }
    std::vector<Bounds> bounds;
    for (std::size_t i = 0; i < graph.crossing_paths.size(); ++i) {
        const auto& area = graph.crossing_paths[i].swept;
        if (area.empty()) continue;
        const auto& link = graph.transitions[i];
        const auto& first = graph.edges.at(link.edges.front());
        const auto& last = graph.edges.at(link.edges.back());
        auto& from = approaches[link.from];
        auto& to = approaches[link.to];
        from.outgoing = to.incoming = true;
        from.directions.insert(arm_direction(graph, first.edge, link.from));
        to.directions.insert(arm_direction(graph, last.edge, link.to));
        from.sections.insert(section[first.lane]);
        to.sections.insert(section[last.lane]);
        bounds.push_back({i, area.project(0.), area.project(std::numbers::pi / 2), section[first.lane]});
    }
    std::ranges::sort(bounds, {}, [](const auto& b) { return b.x.minimum; });
    return bounds;
}

// Один участок может пересекать сам себя, например на карте в форме восьмёрки.
bool crosses_itself(const TransportNetwork& graph, const Transition& a, const Transition& b) {
    for (const auto& first : a.edges) {
        const auto p = network::canonical_shape(graph, graph.edges.at(first).edge);
        for (const auto& second : b.edges) {
            const auto q = network::canonical_shape(graph, graph.edges.at(second).edge);
            for (std::size_t i = 1; i < p.size(); ++i) {
                for (std::size_t j = 1; j < q.size(); ++j) {
                    if (geometry::intersects(p[i - 1], p[i], q[j - 1], q[j])) return true;
                }
            }
        }
    }
    return false;
}

bool independent_paths(const TransportNetwork& graph, const Bounds& first, const Bounds& second) {
    const auto& a = graph.transitions[first.index];
    const auto& b = graph.transitions[second.index];
    if (a.from == b.to && a.to == b.from) return false;
    if (a.from == b.from || a.from == b.to) return graph.nodes.at(a.from).junction;
    if (a.to == b.from || a.to == b.to) return graph.nodes.at(a.to).junction;
    return first.section != second.section || crosses_itself(graph, a, b);
}

// Пары описывают возможные конфликты профилей карты. При выдаче сравниваются
// фактические габариты двух роботов, без исключительного захвата всего перекрёстка.
void find_conflicts(TransportNetwork& graph, const std::vector<Bounds>& bounds) {
    for (auto it = bounds.begin(); it != bounds.end(); ++it) {
        auto& path = graph.crossing_paths[it->index];
        for (auto next = it + 1; next != bounds.end() && next->x.minimum <= it->x.maximum; ++next) {
            if (next->y.minimum > it->y.maximum || next->y.maximum < it->y.minimum) continue;
            if (!independent_paths(graph, *it, *next)) continue;
            auto& other = graph.crossing_paths[next->index];
            if (!path.swept.overlaps(other.swept)) continue;
            path.conflicts.push_back(next->index);
            other.conflicts.push_back(it->index);
        }
    }
}

bool crosses_approach(const NetworkNode& node, const CrossingPath& path) {
    return std::ranges::any_of(path.conflicts, [&](auto other) {
        return std::ranges::find(node.incoming_transitions, other) != node.incoming_transitions.end() ||
               std::ranges::find(node.outgoing_transitions, other) != node.outgoing_transitions.end();
    });
}

void index_stops(TransportNetwork& graph, const Approaches& approaches,
                 const std::vector<Bounds>& bounds, double radius) {
    std::multimap<double, NetworkNode*> stops;
    double reach = radius;
    for (const auto& [id, arm] : approaches) {
        auto& node = graph.nodes.at(id);
        if (!node.allows_stop() || node.junction) continue;
        const auto& tolerance = node.point.position_tolerance;
        const auto angle = std::min(node.point.heading_tolerance.value_or(0.), std::numbers::pi);
        const auto extra = (tolerance ? std::max(tolerance->a, tolerance->b) : 0.) + 2 * radius * std::sin(angle / 2);
        reach = std::max(reach, radius + extra);
        stops.emplace(node.point.position.x, &node);
    }
    for (const auto& path : bounds) {
        const auto& link = graph.transitions[path.index];
        const auto end = stops.upper_bound(path.x.maximum + reach);
        for (auto it = stops.lower_bound(path.x.minimum - reach); it != end; ++it) {
            auto& target = *it->second;
            const auto& point = target.point;
            if (point.position.y < path.y.minimum - reach || point.position.y > path.y.maximum + reach) continue;
            if (point.id == link.from || point.id == link.to) continue;
            if (approaches.at(point.id).sections.contains(path.section) &&
                !crosses_approach(target, graph.crossing_paths[path.index])) continue;
            target.crossing_paths.push_back(path.index);
        }
    }
}

} // namespace

std::vector<GeometryState> additional_configurations(const PlanningRequest& request) {
    std::vector<GeometryState> extra;
    const auto& profiles = request.environment.profiles();
    const bool uses_height = std::ranges::any_of(request.snapshot.robots, [](const RobotState& robot) {
        return robot.geometry && robot.geometry->device_height_m;
    }) && std::ranges::any_of(request.environment.network().edges, [](const auto& entry) {
        return entry.second.edge.min_device_height.has_value();
    });
    for (const auto& robot : request.snapshot.robots) {
        if (!robot.geometry) continue;
        const auto& state = *robot.geometry;
        const auto found = profiles.find(state.profile_id);
        if (found == profiles.end()) continue;
        const auto& known = found->second.possible_loads;
        if (!(uses_height && state.device_height_m) && state.pending_loads.empty() &&
            (!state.loads || state.loads->empty() ||
             (state.loads->size() == 1 && std::ranges::find(known, state.loads->front()) != known.end()))) continue;
        if (std::ranges::none_of(extra, [&](const auto& item) {
            return item.profile_id == state.profile_id && item.device_height_m == state.device_height_m &&
                   item.loads == state.loads && item.pending_loads == state.pending_loads;
        })) extra.push_back(state);
    }
    return extra;
}

void prepare_junctions(TransportNetwork& graph, const GeometryProfiles& profiles, std::span<const GeometryState> observed) {
    graph.crossing_paths.clear();
    if (profiles.empty()) return;
    graph.crossing_paths.resize(graph.transitions.size());
    for (auto& [id, node] : graph.nodes) {
        node.junction = false;
        node.crossing_paths.clear();
    }
    double radius = 0;
    const auto add = [&](const GeometryProfile& profile, const GeometryState& state) {
        auto shape = make_footprint(profile, state);
        if (!shape) return;
        radius = std::max(radius, shape->radius_m() + shape->padding_m());
        add_passages({graph, 1., {}, std::move(*shape), state.device_height_m}, graph.crossing_paths);
    };
    for (const auto& [id, profile] : profiles) {
        add(profile, {id, 0., std::vector<LoadFootprint>{}});
        for (const auto& load : profile.possible_loads) add(profile, {id, 0., std::vector{load}});
    }
    for (const auto& state : observed) add(profiles.at(state.profile_id), state);
    Approaches approaches;
    const auto bounds = catalogue(graph, approaches);
    for (const auto& [id, arm] : approaches) {
        auto& node = graph.nodes.at(id);
        node.junction = node.point.rules.through && arm.incoming && arm.outgoing && arm.directions.size() >= 3;
    }
    find_conflicts(graph, bounds);
    index_stops(graph, approaches, bounds, radius);
}

} // namespace traffic_planning_core::routing
