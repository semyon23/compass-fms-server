#include "traffic/PointPassage.hpp"
#include "traffic/FixedRouteGate.hpp"

#include <boost/geometry.hpp>
#include <boost/geometry/index/rtree.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

namespace traffic {
namespace {

namespace bg = boost::geometry;
namespace bgi = boost::geometry::index;
using Point = bg::model::d2::point_xy<double>;
using Box = bg::model::box<Point>;
using Entry = std::pair<Box, std::size_t>;
using Index = bgi::rtree<Entry, bgi::quadratic<16>>;

struct Zone {
    std::string_view robot;
    Point start;
    Point end;
    double radius;
    // Только фактический корпус из State текущего заказа, не будущая точка base.
    std::optional<std::uint32_t> confirmed_at{};
};

Point position(const GraphNode& node) {
    return {node.x, node.y};
}

Box bounds(const Zone& zone) {
    const auto r = zone.radius;
    return {{std::min(zone.start.x(), zone.end.x()) - r, std::min(zone.start.y(), zone.end.y()) - r},
            {std::max(zone.start.x(), zone.end.x()) + r, std::max(zone.start.y(), zone.end.y()) + r}};
}

bool overlaps(const Zone& point, const Zone& passage) {
    // Ближайшая точка на отрезке. За пределами отрезка проверяются его концы.
    const auto dx = passage.end.x() - passage.start.x();
    const auto dy = passage.end.y() - passage.start.y();
    const auto x = point.start.x() - passage.start.x();
    const auto y = point.start.y() - passage.start.y();
    const auto squared_length = dx * dx + dy * dy;
    const auto along = squared_length > 0 ? std::clamp((x * dx + y * dy) / squared_length, 0.0, 1.0) : 0.0;
    return std::hypot(x - along * dx, y - along * dy) <= point.radius + passage.radius;
}

Index make_index(const std::vector<Zone>& zones) {
    std::vector<Entry> boxes;
    boxes.reserve(zones.size());
    for (std::size_t i = 0; i < zones.size(); ++i) boxes.emplace_back(bounds(zones[i]), i);
    return Index(boxes.begin(), boxes.end());
}

bool confirms_reached(const Graph& graph, const ProtectedRoute& base, const TrafficOccupant& robot) {
    if (!robot.pose || robot.pose->sequence % 2) return false;
    const auto index = robot.pose->sequence / 2;
    if (index < base.reached || index >= base.nodes.size() || graph.nodes[base.nodes[index]].id != robot.node)
        return false;
    // Ключ control содержит id миссии, попытку AddMission и id шага.
    // У повторной попытки шага dispatch добавляет к orderId суффикс -aN.
    const auto step = base.key.rfind('/');
    if (step == std::string::npos || step == 0) return false;
    const auto attempt = base.key.rfind('/', step - 1);
    const auto order = (attempt == std::string::npos ? base.key.substr(0, step) : base.key.substr(0, attempt))
        + "-" + base.key.substr(step + 1);
    const std::string_view observed = robot.pose->order;
    if (observed == order) return true;
    if (!observed.starts_with(order + "-a")) return false;
    const auto retry = observed.substr(order.size() + 2);
    return !retry.empty() && std::ranges::all_of(retry, [](char c) { return c >= '0' && c <= '9'; });
}

const TrafficOccupant* body(const DepartureGeometry& scene, std::string_view id) {
    const auto it = std::ranges::find(scene.fleet, id, &TrafficOccupant::robot);
    if (it == scene.fleet.end() || it->map != scene.graph.map_id || !it->radius ||
        !std::isfinite(*it->radius) || *it->radius < 0) return nullptr;
    return &*it;
}

} // namespace

bool DepartureGeometry::independent(const ProtectedRoute& base, std::string_view other,
                                    std::span<const std::uint32_t> path) const {
    if (base.robot == other || base.reached >= base.nodes.size() || path.size() < 2 ||
        base.nodes.size() != base.edges.size() + 1 || base.map != graph.map_id ||
        base.version != graph.version) return false;
    const auto* a = body(*this, base.robot);
    const auto* b = body(*this, other);
    if (!a || !b || graph.nodes.at(base.nodes[base.reached]).id != a->node) return false;
    if (a->pose && (!std::isfinite(a->pose->x) || !std::isfinite(a->pose->y) ||
                    !confirms_reached(graph, base, *a))) return false;

    const auto pos = [&](auto v) { return position(graph.nodes.at(v)); };
    const auto here = a->pose ? Point{a->pose->x, a->pose->y} : pos(base.nodes[base.reached]);
    const auto gap = *a->radius + *b->radius;
    using Segment = bg::model::segment<Point>;
    for (std::size_t j = 1; j < path.size(); ++j) {
        const Segment lane{pos(path[j - 1]), pos(path[j])};
        if (!(bg::distance(here, lane) > gap)) return false;
        // Рёбра могут пересекаться и без общей вершины на карте.
        for (auto i = base.reached; i < base.edges.size(); ++i) {
            const Segment reserved{pos(base.nodes[i]), pos(base.nodes[i + 1])};
            if (!(bg::distance(reserved, lane) > gap)) return false;
        }
    }
    return true;
}

std::optional<std::size_t> DepartureGeometry::clear_after(
    std::string_view leader, std::span<const std::uint32_t> first,
    std::string_view follower, std::span<const std::uint32_t> second) const {
    if (first.size() < 2 || second.size() < 2 || leader.empty() || follower.empty() ||
        leader == follower) return {};
    const auto* first_body = body(*this, leader);
    const auto* second_body = body(*this, follower);
    if (!first_body || !second_body) return {};
    const auto a = first_body->radius, b = second_body->radius;

    // Проверяем те же пары точка–ребро, что и при выдаче. Одно и то же
    // препятствие может появиться несколько раз. Нужен последний конфликт.
    const auto pos = [&](auto v) { return position(graph.nodes.at(v)); };
    std::size_t clear = 0;
    for (std::size_t i = 0; i < first.size(); ++i) {
        const auto p = pos(first[i]);
        for (std::size_t j = 0; j < second.size(); ++j) {
            const auto q = pos(second[j]);
            if (first[i] == second[j] || (j && overlaps({leader, p, p, *a},
                    {follower, pos(second[j - 1]), q, *b}))) {
                clear = i + 1; // Узел освободится после следующего State.
            }
            if (i && overlaps({follower, q, q, *b}, {leader, pos(first[i - 1]), p, *a}))
                clear = std::max(clear, i); // После проезда ребра достаточно его конца.
        }
    }
    if (clear == first.size()) return {};
    return clear;
}

struct PointPassage::Snapshot {
    explicit Snapshot(const Graph& graph) : graph(graph) {}

    double radius(std::string_view robot) const {
        const auto it = robots.find(robot);
        return it == robots.end() ? 0.0 : it->second;
    }

    Zone point(std::string_view robot, Point center) const { return {robot, center, center, radius(robot)}; }
    Zone passage(std::string_view robot, std::uint32_t edge) const {
        const auto& link = graph.edges[edge];
        return {robot, position(graph.nodes[link.from]), position(graph.nodes[link.to]), radius(robot)};
    }

    const Graph& graph;
    std::map<std::string, double, std::less<>> robots;
    std::optional<std::string> unknown;
    std::vector<Zone> points;
    std::vector<Zone> passages;
    Index point_index;
    Index passage_index;
};

PointPassage::PointPassage(const Graph& graph, std::span<const TrafficOccupant> occupants,
                           std::span<const ProtectedRoute* const> routes, std::optional<ProjectedStop> stop)
    : snapshot_(std::make_unique<Snapshot>(graph)) {
    auto& snapshot = *snapshot_;
    struct Sample {
        const TrafficOccupant* robot;
        std::optional<std::uint32_t> confirmed_at{};
    };
    std::map<std::string_view, Sample, std::less<>> fleet;
    bool has_footprint = false;
    for (const auto& owner : occupants) {
        if (owner.map != graph.map_id) continue;
        if (!owner.radius || !std::isfinite(*owner.radius) || *owner.radius < 0) {
            snapshot.unknown = owner.robot;
            return;
        }
        fleet.emplace(owner.robot, Sample{&owner});
        snapshot.robots.emplace(owner.robot, *owner.radius);
        has_footprint |= *owner.radius > 0;
    }
    if (!has_footprint) return;

    for (const auto* base : routes) {
        const auto known = snapshot.robots.find(base->robot);
        const auto sample = fleet.find(base->robot);
        if (known == snapshot.robots.end()) continue;
        const auto& robot = *sample->second.robot;
        const auto owner = std::string_view(known->first);
        const bool observed_progress = confirms_reached(graph, *base, robot);
        if (observed_progress && robot.pose->sequence / 2 == base->reached && !robot.stationary)
            sample->second.confirmed_at = base->nodes[base->reached];
        // Пока поток роботов не подтвердил прогресс, держим и предыдущие рёбра.
        const auto first = observed_progress ? base->reached : 0;
        for (auto i = first; i < base->edges.size(); ++i)
            snapshot.passages.push_back(snapshot.passage(owner, base->edges[i]));
        for (auto i = first; i < base->nodes.size(); ++i) {
            // На уже достигнутой точке ниже учитывается фактический корпус.
            if (i == first && observed_progress) continue;
            snapshot.points.push_back(snapshot.point(owner, position(graph.nodes[base->nodes[i]])));
        }
    }

    for (const auto& [owner, radius] : snapshot.robots) {
        const auto& sample = fleet.at(owner);
        const auto& robot = *sample.robot;
        if (robot.pose) {
            snapshot.points.push_back(snapshot.point(owner, {robot.pose->x, robot.pose->y}));
            snapshot.points.back().confirmed_at = sample.confirmed_at;
        } else if (const auto node = graph.find_node(robot.node)) {
            snapshot.points.push_back(snapshot.point(owner, position(graph.nodes[*node])));
        }
    }
    if (stop) {
        const auto owner = snapshot.robots.find(stop->robot);
        if (owner != snapshot.robots.end())
            snapshot.points.push_back(snapshot.point(owner->first, position(graph.nodes[stop->node])));
    }

    snapshot.point_index = make_index(snapshot.points);
    snapshot.passage_index = make_index(snapshot.passages);
}

PointPassage::~PointPassage() = default;
PointPassage::PointPassage(PointPassage&&) noexcept = default;
PointPassage& PointPassage::operator=(PointPassage&&) noexcept = default;

std::optional<std::string_view> PointPassage::unknown_geometry() const {
    if (snapshot_->unknown) return *snapshot_->unknown;
    return std::nullopt;
}

std::optional<std::string_view> PointPassage::edge_blocker(std::string_view robot, std::uint32_t edge) const {
    const auto& snapshot = *snapshot_;
    if (snapshot.points.empty()) return std::nullopt;
    const auto next = snapshot.passage(robot, edge);
    for (auto it = snapshot.point_index.qbegin(bgi::intersects(bounds(next))); it != snapshot.point_index.qend(); ++it) {
        const auto& point = snapshot.points[it->second];
        if (point.robot != robot && overlaps(point, next)) return point.robot;
    }
    return std::nullopt;
}

std::optional<std::string_view> PointPassage::node_blocker(std::string_view robot, std::uint32_t node) const {
    const auto& snapshot = *snapshot_;
    if (snapshot.passages.empty()) return std::nullopt;
    const auto next = snapshot.point(robot, position(snapshot.graph.nodes[node]));
    for (auto it = snapshot.passage_index.qbegin(bgi::intersects(bounds(next))); it != snapshot.passage_index.qend(); ++it) {
        const auto& passage = snapshot.passages[it->second];
        if (passage.robot != robot && overlaps(next, passage)) return passage.robot;
    }
    return std::nullopt;
}

bool PointPassage::clear(std::string_view robot, std::uint32_t edge, std::uint32_t to) const {
    return !unknown_geometry() && !edge_blocker(robot, edge) && !node_blocker(robot, to);
}

bool PointPassage::only_body_at_join(std::string_view robot, std::string_view peer,
                                     std::uint32_t incoming, std::uint32_t outgoing) const {
    const auto& s = *snapshot_;
    const auto join = s.graph.edges[incoming].to;
    if (s.unknown || s.graph.edges[outgoing].from != join) return false;
    const auto center = s.point(robot, position(s.graph.nodes[join]));

    // Первое совпадение в индексе может скрыть другой корпус или будущий
    // резерв даже того же робота. Проверяем все пересечения на обоих рёбрах.
    bool found = false;
    for (auto edge : {incoming, outgoing}) {
        const auto lane = s.passage(robot, edge);
        for (auto it = s.point_index.qbegin(bgi::intersects(bounds(lane))); it != s.point_index.qend(); ++it) {
            const auto& point = s.points[it->second];
            if (point.robot == robot || !overlaps(point, lane)) continue;
            if (point.robot != peer || point.confirmed_at != join || !overlaps(point, center)) return false;
            found = true;
        }
    }
    // Через сам стык может проходить уже разрешённое ребро третьего робота.
    for (auto it = s.passage_index.qbegin(bgi::intersects(bounds(center))); it != s.passage_index.qend(); ++it) {
        const auto& lane = s.passages[it->second];
        if (lane.robot != robot && lane.robot != peer && overlaps(center, lane)) return false;
    }
    return found;
}

} // namespace traffic
