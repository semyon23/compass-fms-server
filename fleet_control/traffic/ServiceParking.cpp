#include "traffic/ServiceParking.hpp"

#include "traffic/GrantWindow.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/TransitYield.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <utility>

namespace traffic {
namespace {
using Node = std::uint32_t;
using Action = ParkingCost::Action;
constexpr double no_route = std::numeric_limits<double>::infinity();

// Допуск служебного выезда требует, чтобы весь путь поместился в одну base.
// Одна волна на ребро даёт нижнюю оценку для всех достижимых мест.
// Занятость и геометрию проверяем позже, только для выгодных вариантов.
using Option = std::pair<double, Node>;
std::vector<Option> options(const routing::Router& router, std::size_t count, Node from, double limit) {
    std::vector<double> best(count, no_route);
    best[from] = 0;
    std::map<Node, double> wave{{from, 0}};
    std::vector<Node> seen;
    for (std::size_t depth = 0; depth < GrantWindow::intersection_lookahead && !wave.empty(); ++depth) {
        std::map<Node, double> next;
        for (const auto& [node, elapsed] : wave) {
            router.each_exit(node, [&](auto, Node to, double seconds) {
                const auto time = elapsed + seconds;
                if (time >= limit || time >= best[to]) return;
                if (!std::isfinite(best[to])) seen.push_back(to);
                best[to] = time;
                next[to] = time;
            });
        }
        wave = std::move(next);
    }
    std::vector<Option> result;
    for (auto node : seen) result.emplace_back(best[node], node);
    std::ranges::sort(result);
    return result;
}

// Резервы соседей действуют при каждом допуске. Для сравнения стоимости
// будущих путей оставляем только стоянки и конечные резервы.
struct Comparison {
    const Graph& graph;
    routing::Router& router;
    const GrantWindow& window;
    const TransitSnapshot& snapshot;
    const std::string& robot;
    const ServiceVisit& visit;
    Node point;
    std::vector<TrafficOccupant> parked;
    std::vector<routing::Route> direct;

    void add_leg(Node start, Node end) {
        if (start == end) return;
        const PointPassage geometry(graph, parked, {});
        auto leg = router.route(start, std::span(&end, 1), [&](auto edge, auto to) {
            return geometry.clear(visit.robot, edge, to);
        });
        if (leg) direct.push_back(std::move(*leg));
    }

    double detour_seconds(Node stop) const {
        const PointPassage geometry(graph, parked, {}, ProjectedStop{robot, stop});
        double extra = 0;
        const auto clear = [&](auto edge, auto to) {
            return to != stop && geometry.clear(visit.robot, edge, to);
        };
        for (const auto& leg : direct) {
            if (leg.nodes.front() == stop) return no_route;
            // Не пересчитываем путь, если стоянка не затрагивает его рёбра.
            if (std::ranges::all_of(leg.edges, [&](auto e) { return clear(e, graph.edges[e].to); })) continue;
            const auto bypass = router.route(leg.nodes.front(), std::span(leg.nodes).last(1), clear);
            if (!bypass) return no_route;
            extra += std::max(0., bypass->seconds - leg.seconds);
        }
        return extra;
    }

    // Каждое улучшение уменьшает предел для оставшихся вариантов.
    template<class Check>
    void alternatives(Node from, Node skip, const double& limit, const Check& check) const {
        for (const auto& [seconds, stop] : options(router, graph.nodes.size(), from, limit)) {
            if (seconds >= limit) break;
            if (stop == skip || stop == point || window.is_junction(stop) ||
                std::ranges::contains(snapshot.goals, stop)) continue;
            // Коридор проверяет сам допуск. У боковой стоянки корпус тоже
            // может задеть соседнее ребро, даже если на нём нет её узла.
            if (!window.inside_corridor(stop) && !preserves_passages_at_stop(graph, snapshot, robot, stop))
                continue;
            check(stop);
        }
    }

    double repeat_seconds(Node stop, double bypass) const {
        auto limit = std::min(bypass, TransitYield::max_wait_seconds) - TransitYield::state_margin_seconds;
        if (limit <= 0) return no_route;
        std::vector fleet(snapshot.occupants.begin(), snapshot.occupants.end());
        auto& idle = *std::ranges::find(fleet, robot, &TrafficOccupant::robot);
        idle.node = graph.nodes[stop].id;
        idle.pose.reset();
        const TransitSnapshot after{fleet, snapshot.bases, snapshot.goals, snapshot.exits, snapshot.passages};

        double result = no_route;
        alternatives(stop, point, limit, [&](Node end) {
            // Отвод не должен вернуть робота через освобождённую точку
            // или поставить его дальше на тот же короткий путь.
            const auto move = transit_parking_path(graph, router, window, after, robot, stop, end);
            if (!move || move->seconds >= limit || std::ranges::contains(move->nodes, point) ||
                detour_seconds(end) > 0) return;
            limit = move->seconds;
            result = limit + TransitYield::state_margin_seconds;
        });
        return result;
    }

    ParkingCost cost(const routing::Route& path) const {
        const auto stop = path.nodes.back();
        const auto bypass = detour_seconds(stop);
        if (bypass == 0) return {Action::Clear, path.seconds, 0};
        // Один отвод и ожидание его подтверждения. Без свободного выезда
        // не считаем, что занятый участок освободится сам по таймеру.
        const auto repeat = repeat_seconds(stop, bypass);
        if (repeat < bypass) return {Action::MoveAgain, path.seconds, repeat};
        if (!std::isfinite(bypass)) return {Action::NoExit, path.seconds, no_route};
        return {Action::Detour, path.seconds, bypass};
    }

    ServiceParkingChoice select(routing::Route nearest) const {
        const auto initial = cost(nearest);
        ServiceParkingChoice best{std::move(nearest), initial, initial};
        if (initial.action == Action::Clear) return best;
        auto limit = initial.total_seconds();
        alternatives(point, best.route.nodes.back(), limit, [&](Node stop) {
            auto path = window.inside_corridor(stop)
                ? near_point_departure(graph, router, window, snapshot, robot, point, stop)
                : transit_parking_path(graph, router, window, snapshot, robot, point, stop);
            if (!path || path->seconds >= limit) return;
            const auto candidate = cost(*path);
            if (candidate.total_seconds() >= limit) return;
            best.route = std::move(*path);
            best.selected = candidate;
            limit = candidate.total_seconds();
        });
        return best;
    }
};
} // namespace

ServiceParkingChoice choose_service_parking(const Graph& graph, routing::Router& router, const GrantWindow& window,
    const TransitSnapshot& snapshot, const std::string& robot, const ServiceVisit& visit, routing::Route nearest) {
    auto parked = parking_fleet(graph, snapshot, snapshot.occupants);
    const auto owner = std::ranges::find(parked, robot, &TrafficOccupant::robot);
    const auto guest = std::ranges::find(parked, visit.robot, &TrafficOccupant::robot);
    if (owner == parked.end() || !owner->stationary || owner->has_mission || owner->map != graph.map_id ||
        guest == parked.end() || guest->map != graph.map_id || visit.robot.empty() || visit.robot == robot ||
        nearest.nodes.empty() || nearest.nodes.front() >= graph.nodes.size() || nearest.nodes.back() >= graph.nodes.size() ||
        owner->node != graph.nodes[nearest.nodes.front()].id || visit.approach >= graph.nodes.size() ||
        (visit.next && *visit.next >= graph.nodes.size())) {
        const ParkingCost invalid{Action::NoExit, nearest.seconds, no_route};
        return {std::move(nearest), invalid, invalid};
    }
    owner->node.clear();
    owner->pose.reset();
    const auto point = nearest.nodes.front();
    Comparison compare{graph, router, window, snapshot, robot, visit, point, std::move(parked), {}};
    compare.add_leg(visit.approach, point);
    if (visit.next) compare.add_leg(point, *visit.next);
    return compare.select(std::move(nearest));
}

} // namespace traffic
