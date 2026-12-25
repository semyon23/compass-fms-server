#include "traffic/TransitYield.hpp"

#include "missions/WorkPoint.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/ServiceParking.hpp"

#include <algorithm>
#include <utility>

namespace traffic {

std::vector<TrafficOccupant> parking_fleet(const Graph& graph, const TransitSnapshot& snapshot,
                                           std::span<const TrafficOccupant> fleet) {
    std::vector<TrafficOccupant> parked(fleet.begin(), fleet.end());
    for (auto& robot : parked) {
        const auto base = std::ranges::find(snapshot.bases, robot.robot, &ProtectedRoute::robot);
        if (base != snapshot.bases.end() && base->map == graph.map_id &&
            base->terminal_parking && !base->nodes.empty()) {
            robot.node = graph.nodes[base->nodes.back()].id;
            robot.pose.reset();
        } else if (!robot.stationary || robot.has_mission) {
            robot.node.clear();
            robot.pose.reset();
        }
    }
    return parked;
}

namespace {

constexpr std::size_t max_parking_choices = 3;
constexpr std::size_t search_limit = 4'000;

PointPassage body_at_stop(const Graph& graph, const TransitSnapshot& snapshot,
                          const std::string& robot, std::uint32_t stop) {
    std::vector dimensions(snapshot.occupants.begin(), snapshot.occupants.end());
    for (auto& occupant : dimensions) {
        occupant.node.clear();
        occupant.pose.reset();
    }

    // Сравниваем корпус уступающего в новой точке с рёбрами соседей.
    // Реальные положения и уже выданные base проверяются отдельно.
    return PointPassage(graph, dimensions, {}, ProjectedStop{robot, stop});
}

} // namespace

bool preserves_passages_at_stop(const Graph& graph, const TransitSnapshot& snapshot,
                                const std::string& robot, std::uint32_t stop) {
    if (snapshot.passages.empty()) return true;
    const auto parked = body_at_stop(graph, snapshot, robot, stop);
    return !parked.unknown_geometry() && std::ranges::none_of(snapshot.passages, [&](const auto& passage) {
        if (passage.robot == robot) return false;
        const auto& edge = graph.edges.at(passage.edge);
        return edge.from == stop || edge.to == stop || parked.edge_blocker(passage.robot, passage.edge).has_value();
    });
}

namespace {
std::optional<routing::Route> parking_path(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const TransitSnapshot& snapshot, const std::string& robot,
    std::uint32_t from, const std::function<bool(std::uint32_t)>& can_park,
    const std::function<bool(const routing::Route&, std::span<const std::uint32_t>)>& accept = {}) {
    const ResourceMap resources(graph);
    std::vector<std::uint32_t> occupied, parked;
    std::vector<const ProtectedRoute*> issued;
    std::vector<bool> lanes(resources.size());
    for (const auto& peer : snapshot.occupants) {
        if (peer.map.empty()) return {};
        if (peer.robot == robot || peer.map != graph.map_id) continue;
        if (auto node = graph.find_node(peer.node)) {
            occupied.push_back(*node);
            if (peer.stationary && !peer.has_mission) parked.push_back(*node);
        }
    }

    for (const auto& base : snapshot.bases) {
        if (base.robot == robot) return {};
        if (base.map != graph.map_id) continue;
        if (base.version != graph.version || base.reached >= base.nodes.size() ||
            base.edges.size() + 1 != base.nodes.size()) return {};
        const auto live = std::span(base.nodes).subspan(base.reached);
        issued.push_back(&base);
        occupied.insert(occupied.end(), live.begin(), live.end());
        for (auto edge : std::span(base.edges).subspan(base.reached)) lanes[resources.lane_resource(edge)] = true;
        if (base.terminal_parking) parked.push_back(live.back());
    }
    const PointPassage geometry(graph, snapshot.occupants, issued);
    if (geometry.unknown_geometry() || geometry.node_blocker(robot, from) ||
        std::ranges::find(occupied, from) != occupied.end()) return {};

    auto bases = std::vector(snapshot.bases.begin(), snapshot.bases.end());
    // У свободного робота ещё нет заказа. Для оценки защищаем его старт на копии.
    const ProtectedRoute origin{robot, "transit-departure", graph.map_id, graph.version, {from}, {}, 0};
    bases.push_back(origin);
    std::vector<bool> passage_nodes(graph.nodes.size());
    for (const auto& passage : snapshot.passages) {
        if (passage.robot == robot) continue;
        const auto& edge = graph.edges.at(passage.edge);
        passage_nodes[edge.from] = true;
        passage_nodes[edge.to] = true;
    }
    std::vector<std::uint32_t> rejected;
    for (std::size_t attempt = 0; attempt < max_parking_choices; ++attempt) {
        auto path = work_point::departure(graph, router, window, from, occupied, snapshot.goals,
            snapshot.exits, parked,
            [&](auto edge, auto to) { return !lanes[resources.lane_resource(edge)] && geometry.clear(robot, edge, to); },
            [&](auto node) {
                return can_park(node) && (!window.inside_corridor(node) || !passage_nodes[node]) &&
                    !std::ranges::contains(rejected, node);
            }, search_limit, true);
        if (!path) return {};
        const auto stop = path->nodes.back();
        const ProtectedRoute wanted{robot, origin.key, graph.map_id, graph.version, path->nodes, path->edges, 0};
        if ((!window.inside_corridor(stop) || preserves_passages_at_stop(graph, snapshot, robot, stop)) &&
            transit_departure_grant(graph, window, snapshot.occupants, bases, wanted).granted &&
            (!accept || accept(*path, parked))) return path;
        rejected.push_back(stop);
    }
    return {};
}

bool keeps_parked_exits(const Graph& graph, std::span<const TrafficOccupant> before,
                       std::span<const TrafficOccupant> after) {
    const PointPassage old_geometry(graph, before, {});
    const PointPassage new_geometry(graph, after, {});
    std::vector<std::vector<std::uint32_t>> exits(graph.nodes.size());
    for (std::uint32_t i = 0; i < graph.edges.size(); ++i) {
        const auto& edge = graph.edges[i];
        if (edge.from != edge.to && edge.max_speed != 0) exits[edge.from].push_back(i);
    }
    const auto can_exit = [&](const TrafficOccupant& robot, const PointPassage& geometry,
                              std::span<const TrafficOccupant> fleet) {
        const auto from = graph.find_node(robot.node);
        return from && std::ranges::any_of(exits[*from], [&](auto index) {
            const auto& edge = graph.edges[index];
            const auto occupied = std::ranges::any_of(fleet, [&](const TrafficOccupant& peer) {
                return peer.robot != robot.robot && peer.map == graph.map_id && peer.node == graph.nodes[edge.to].id;
            });
            return !occupied && geometry.clear(robot.robot, index, edge.to);
        });
    };
    // В проекции меняется только позиция робота, порядок записей сохраняется.
    for (std::size_t i = 0; i < after.size(); ++i) {
        const auto& robot = after[i];
        if (robot.map != graph.map_id || !robot.stationary || robot.has_mission) continue;
        if ((robot.node != before[i].node || can_exit(before[i], old_geometry, before)) &&
            !can_exit(robot, new_geometry, after))
            return false;
    }
    return true;
}

bool keeps_continuations(const Graph& graph, routing::Router& router, const TransitSnapshot& snapshot,
                         std::span<const TrafficOccupant> projected) {
    if (snapshot.exits.empty()) return true;
    // Для будущего движения оставляем в геометрии стоянки. Проезжающий
    // робот нужен для своих габаритов, его текущая поза здесь временная.
    const PointPassage before(graph, parking_fleet(graph, snapshot, snapshot.occupants), {});
    const PointPassage after(graph, parking_fleet(graph, snapshot, projected), {});
    const auto reaches = [&](const ParkingContinuation& step, const PointPassage& geometry) {
        return !geometry.node_blocker(step.robot, step.from) &&
            router.route(step.from, std::span(&step.goal, 1),
                [&](auto edge, auto to) { return geometry.clear(step.robot, edge, to); }).has_value();
    };
    return std::ranges::none_of(snapshot.exits, [&](const ParkingContinuation& step) {
        return !step.robot.empty() && !reaches(step, after) && reaches(step, before);
    });
}

bool parking_leaves_exits(const Graph& graph, routing::Router& router, const TransitSnapshot& snapshot,
                          std::span<const TrafficOccupant> projected) {
    return keeps_parked_exits(graph, snapshot.occupants, projected) &&
           keeps_continuations(graph, router, snapshot, projected);
}

} // namespace

GateResult transit_departure_grant(const Graph& graph, const GrantWindow& window,
    std::span<const TrafficOccupant> occupants, std::span<const ProtectedRoute> bases,
    const ProtectedRoute& wanted) {
    // Все перекрёстки этой base должны помещаться в штатный горизонт очередности.
    if (wanted.reached != 0 || wanted.edges.empty() || wanted.edges.size() > GrantWindow::intersection_lookahead ||
        wanted.nodes.size() != wanted.edges.size() + 1 ||
        wanted.nodes.front() == wanted.nodes.back() ||
        window.is_junction(wanted.nodes.back())) {
        return {false, "no parking stop within the transit grant"};
    }
    auto result = FixedRouteGate{}.check(graph, occupants, bases, wanted);
    if (result.released_nodes != wanted.nodes.size()) result.granted = false;
    return result;
}

std::optional<routing::Route> transit_parking_path(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const TransitSnapshot& snapshot, const std::string& robot,
    std::uint32_t from, std::uint32_t destination) {
    auto path = parking_path(graph, router, window, snapshot, robot, from,
        [&](auto node) { return node == destination; });
    if (!path) return {};
    std::vector projected(snapshot.occupants.begin(), snapshot.occupants.end());
    const auto occupant = std::ranges::find(projected, robot, &TrafficOccupant::robot);
    if (occupant == projected.end()) return {};
    occupant->node = graph.nodes[destination].id;
    occupant->pose.reset();
    return parking_leaves_exits(graph, router, snapshot, projected)
        ? std::move(path) : std::nullopt;
}

std::optional<routing::Route> near_point_departure(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const TransitSnapshot& snapshot, const std::string& robot,
    std::uint32_t from, std::optional<std::uint32_t> destination) {
    // Въезд только рассматривается. Меняем положение владельца на копии.
    std::vector fleet(snapshot.occupants.begin(), snapshot.occupants.end());
    const auto owner = std::ranges::find(fleet, robot, &TrafficOccupant::robot);
    if (from >= graph.nodes.size() || owner == fleet.end() || owner->map != graph.map_id) return {};
    owner->node = graph.nodes[from].id;
    owner->pose.reset();
    owner->has_mission = true;
    const TransitSnapshot at_point{fleet, snapshot.bases, snapshot.goals, snapshot.exits, snapshot.passages};
    // У заявки в очереди может ещё не быть исполнителя. Проверяем габарит
    // самого широкого из остальных роботов этой карты.
    std::string_view guest;
    double radius = -1;
    for (const auto& peer : fleet) {
        if (peer.map == graph.map_id && peer.robot != robot && peer.radius && *peer.radius > radius) {
            guest = peer.robot;
            radius = *peer.radius;
        }
    }
    const auto candidate = [&](auto node) {
        return window.inside_corridor(node) && (!destination || node == *destination);
    };
    const auto safe = [&](const routing::Route& path, std::span<const std::uint32_t> parked) {
        // Выехать из общей точки и освободить въезд надо одной обычной base.
        const auto count = path.edges.size();
        const auto end = window.junction_end(std::span(path.nodes).first(1), path.nodes, count, true,
                                              [&](auto i) { return i == count; });
        if (end && *end != count) return false;
        const auto stop = path.nodes.back();
        if (std::ranges::any_of(snapshot.goals, [&](auto goal) { return window.single_access(goal) == stop; }))
            return false;

        // Для ещё не назначенных заявок сохраняем связь обеих сторон коридора.
        const auto left = path.nodes[count - 1];
        const auto other = std::ranges::find_if(graph.edges, [&](const auto& e) {
            return e.from == stop && e.to != stop && e.to != left;
        });
        if (other == graph.edges.end()) return false;
        const auto body = body_at_stop(graph, at_point, robot, stop);
        if (window.single_access(from) && body.edge_blocker(guest, path.edges.front())) return false;
        const auto bypass = [&](std::uint32_t edge, std::uint32_t to) {
            return to != stop && !std::ranges::contains(parked, to) && !body.edge_blocker(guest, edge);
        };
        if (!router.route(left, std::span(&other->to, 1), bypass, search_limit) ||
            !router.route(other->to, std::span(&left, 1), bypass, search_limit)) return false;

        auto after = fleet;
        auto& idle = after[owner - fleet.begin()];
        idle.node = graph.nodes[stop].id;
        idle.stationary = true;
        idle.has_mission = false;
        return parking_leaves_exits(graph, router, at_point, after);
    };
    return parking_path(graph, router, window, at_point, robot, from, candidate, safe);
}

std::optional<TransitYield> plan_transit_yield(const Graph& graph, routing::Router& router,
    const GrantWindow& window, const TransitSnapshot& snapshot, const ProtectedRoute& wanted,
    std::span<const std::string> idle, double budget) {
    const auto own = std::ranges::find(snapshot.bases, wanted.robot, &ProtectedRoute::robot);
    if (own == snapshot.bases.end() || own->reached + 1 != own->nodes.size() ||
        own->nodes.size() >= wanted.nodes.size() || idle.empty() || !(budget > 0)) return {};
    budget = std::min(budget, TransitYield::max_wait_seconds);
    const auto tail = std::span(wanted.nodes).subspan(own->reached);
    const FixedRouteGate gate;

    // Определяем всех, кого надо убрать с короткого пути. Это расчёт на копии;
    // фактические резервы остаются в снимке и при расчёте каждого переезда.
    std::vector optimistic(snapshot.occupants.begin(), snapshot.occupants.end());
    std::vector<std::string> blockers;
    for (;;) {
        const auto clear = gate.plan_extension(graph, optimistic, snapshot.bases, wanted, [](auto) { return true; });
        if (clear.granted && clear.released_nodes == wanted.nodes.size()) break;
        if (blockers.size() == TransitYield::max_movers || std::ranges::find(idle, clear.blocking_robot) == idle.end() ||
            std::ranges::find(snapshot.bases, clear.blocking_robot, &ProtectedRoute::robot) != snapshot.bases.end()) return {};
        const auto peer = std::ranges::find(optimistic, clear.blocking_robot, &TrafficOccupant::robot);
        if (peer == optimistic.end() || peer->robot == wanted.robot || !peer->stationary || peer->has_mission ||
            peer->node == graph.nodes[tail.back()].id || !graph.find_node(peer->node)) return {};
        blockers.push_back(peer->robot);
        optimistic.erase(peer);
    }
    if (blockers.empty()) return {};

    std::optional<TransitYield> best;
    std::vector projected(snapshot.occupants.begin(), snapshot.occupants.end());
    TransitYield candidate;
    const auto search = [&](auto& search, std::size_t index) -> void {
        if (index == blockers.size()) {
            if (gate.check(graph, projected, snapshot.bases, wanted).granted) {
                best = candidate;
                budget = candidate.seconds;
            }
            return;
        }
        const auto& robot = blockers[index];
        const auto item = std::ranges::find(projected, robot, &TrafficOccupant::robot);
        const auto from = *graph.find_node(item->node);
        const auto original = *item;
        std::vector<std::uint32_t> rejected;
        for (std::size_t attempt = 0; attempt < max_parking_choices; ++attempt) {
            const TransitSnapshot frame{projected, snapshot.bases, snapshot.goals, snapshot.exits, snapshot.passages};
            auto path = parking_path(graph, router, window, frame, robot, from, [&](auto node) {
                return std::ranges::find(tail, node) == tail.end() &&
                       std::ranges::find(rejected, node) == rejected.end();
            });
            if (!path) return;
            const auto estimate = path->seconds + TransitYield::state_margin_seconds;
            if (candidate.seconds + estimate >= budget) return;
            rejected.push_back(path->nodes.back());
            item->node = graph.nodes[path->nodes.back()].id;
            item->pose.reset();
            candidate.moves.push_back({robot, std::move(*path)});
            const auto elapsed = candidate.seconds;
            candidate.seconds += estimate;
            if (parking_leaves_exits(graph, router, snapshot, projected)) search(search, index + 1);
            candidate.seconds = elapsed;
            candidate.moves.pop_back();
            *item = original;
        }
    };

    search(search, 0);
    if (blockers.size() == 2) {
        std::ranges::reverse(blockers);
        search(search, 0);
    }
    return best;
}

} // namespace traffic
