#include "ParkingExit.hpp"
#include "traffic/FixedRouteGate.hpp"
#include "traffic/PointPassage.hpp"

#include <algorithm>
#include <unordered_set>
#include <utility>
#include <vector>

namespace traffic {

namespace {
using DepartureEdgeCheck = std::function<bool(const ParkingContinuation&, std::uint32_t)>;

std::optional<std::size_t> blocked_after_stop(routing::Router& router, std::uint32_t parking,
    std::span<const std::uint32_t> parked, std::span<const ParkingContinuation> continuations,
    const DepartureEdgeCheck& after_edge = {});

std::optional<routing::Route> departure_prefix(
    const Graph& graph, routing::Router& router, const ProtectedRoute& planned,
    std::optional<std::uint32_t> access, std::span<const TrafficOccupant> occupants,
    std::span<const ProtectedRoute> projected, const ServiceDepartureLimits& limits,
    std::size_t free_nodes) {
    if (free_nodes <= (access ? 2UL : 1UL)) return {};
    const auto start = planned.nodes.front();
    const auto goal = planned.nodes.back();
    const auto forward = std::span(planned.nodes).subspan(1);
    if (std::ranges::find(forward, start) != forward.end()) return {};

    // Зарезервированная конечная стоянка не считается временным препятствием.
    // После остановки должен оставаться путь к цели вне общей точки и её въезда.
    std::vector<std::uint32_t> blocked(limits.parked.begin(), limits.parked.end());
    blocked.push_back(start);
    if (access) blocked.push_back(*access);

    // Для чужого продолжения добавляем только корпус новой стоянки.
    // Положения остальных роботов уже учтены в проверке физического префикса.
    std::vector<TrafficOccupant> dimensions(occupants.begin(), occupants.end());
    for (auto& robot : dimensions) {
        robot.node.clear();
        robot.pose.reset();
    }
    const auto safe_stop = [&](std::size_t i) {
        const auto node = planned.nodes[i];
        if (node == access || !limits.can_wait(node) ||
            !parking_exit_available(router, {node, goal}, blocked)) return false;
        const PointPassage parked_body(graph, dimensions, {}, ProjectedStop{planned.robot, node});
        if (parked_body.unknown_geometry()) return false;
        return !blocked_after_stop(router, node, limits.parked, limits.continuations,
            [&](const auto& peer, std::uint32_t edge) {
                return !parked_body.edge_blocker(peer.robot, edge);
            });
    };

    const auto clear = std::min(free_nodes - 1, GrantWindow::intersection_lookahead);
    const auto initial = std::span(planned.nodes).first(1);
    // Граница должна выдаваться штатно на следующем шаге.
    const auto junction = limits.window.junction_end(initial, planned.nodes, clear, false, safe_stop);
    const auto end = junction ? *junction : limits.window.limit(std::span(planned.nodes).first(clear + 1),
        std::span(planned.edges).first(clear), 0, limits.can_wait, safe_stop);
    if (!end) return {};

    auto prefix = planned;
    prefix.nodes.resize(end + 1);
    prefix.edges.resize(end);
    if (!FixedRouteGate{}.check(graph, occupants, projected, prefix).granted) return {};
    const auto seconds = router.path_seconds(prefix.edges);
    return routing::Route{std::move(prefix.nodes), std::move(prefix.edges), seconds};
}
} // namespace

bool parking_exit_available(routing::Router& router, const ParkingContinuation& step,
                            std::span<const std::uint32_t> parked) {
    const std::unordered_set<std::uint32_t> occupied(parked.begin(), parked.end());
    if (occupied.contains(step.from) || occupied.contains(step.goal)) return false;
    return router.route(step.from, std::span(&step.goal, 1),
        [&](std::uint32_t, std::uint32_t to) { return !occupied.contains(to); }).has_value();
}

bool service_departure_clear(const Graph& graph, std::uint32_t stop, std::uint32_t access,
                             std::span<const std::string> departure, std::span<const std::uint32_t> occupied) {
    if (departure.size() < 3 || departure.front() != graph.nodes.at(stop).id ||
        departure[1] != graph.nodes.at(access).id) return false;

    // Подъезд нужен следующему роботу только после выезда за него.
    for (const auto& id : departure.subspan(2)) {
        if (id == departure[0] || id == departure[1]) return false;
    }
    const std::unordered_set<std::uint32_t> blocked(occupied.begin(), occupied.end());
    return std::ranges::all_of(departure, [&](const auto& id) {
        const auto node = graph.find_node(id);
        return node && !blocked.contains(*node);
    });
}

std::optional<routing::Route> service_departure_route(
    const Graph& graph, routing::Router& router, const ProtectedRoute& planned,
    std::optional<std::uint32_t> access, std::span<const TrafficOccupant> occupants,
    const std::map<std::string, ProtectedRoute>& held, bool allow_detour, const ServiceDepartureLimits* limits) {
    if (planned.nodes.size() < 2 || planned.reached != 0 ||
        planned.map != graph.map_id || planned.version != graph.version) return {};
    const auto stop = planned.nodes.front();
    const auto goal = planned.nodes.back();
    // У кармана нужно освободить точку вместе с её единственным подъездом.
    if (goal == stop || access == goal) return {};

    std::vector<ProtectedRoute> projected;
    projected.reserve(held.size() + 1);
    for (const auto& [robot, route] : held) {
        if (robot == planned.robot || route.map != graph.map_id) continue;
        if (route.version != graph.version || route.reached >= route.nodes.size()) return {};
        projected.push_back(route);
    }
    // Собственный подъезд к этому моменту пройден. Соседи держат свои base.
    projected.push_back({planned.robot, planned.key, graph.map_id, graph.version, {stop}, {}, 0});

    // Штатный допуск проверит занятые узлы, встречные рёбра и габариты.
    auto result = FixedRouteGate{}.plan_extension(graph, occupants, projected, planned,
        [](std::uint32_t) { return false; }, allow_detour ? &router : nullptr);
    const auto& nodes = result.detour ? result.detour->nodes : planned.nodes;
    if (access && (nodes.size() < 3 || nodes[1] != *access ||
        std::ranges::any_of(std::span(nodes).subspan(2), [&](auto node) {
            return node == stop || node == *access;
        }))) return {};

    if (!result.granted || result.released_nodes != nodes.size()) {
        if (!limits || !limits->can_wait || !allow_detour || result.detour) return {};
        if (auto direct = departure_prefix(graph, router, planned, access, occupants, projected,
                                           *limits, result.free_nodes)) return direct;

        // Прямой выезд закрыт. Проверяем, какой подъезд к объезду сможет
        // выдать обычный планировщик после подтверждения следующего шага.
        auto alternative = FixedRouteGate{}.plan_extension(graph, occupants, projected, planned,
            limits->can_wait, &router, nullptr, false, &limits->window);
        if (!alternative.granted || !alternative.detour) return {};
        auto& via = *alternative.detour;
        if (via.nodes.back() != goal || (access && (via.nodes.size() < 3 || via.nodes[1] != *access ||
            std::ranges::contains(std::span(via.nodes).subspan(2), *access)))) return {};
        auto branch = planned;
        branch.nodes = std::move(via.nodes);
        branch.edges = std::move(via.edges);
        // Весь оставшийся маршрут остаётся в horizon. Для допуска годится
        // только проверенная часть до остановки за общим въездом.
        return departure_prefix(graph, router, branch, access, occupants, projected,
                                *limits, alternative.released_nodes);
    }
    if (result.detour) return std::move(result.detour);
    return routing::Route{planned.nodes, planned.edges, router.path_seconds(planned.edges)};
}

std::optional<std::size_t> parking_blocks_exit(
    routing::Router& router, std::uint32_t parking,
    std::span<const std::uint32_t> parked,
    std::span<const ParkingContinuation> continuations) {
    return blocked_after_stop(router, parking, parked, continuations);
}

namespace {
std::optional<std::size_t> blocked_after_stop(
    routing::Router& router, std::uint32_t parking, std::span<const std::uint32_t> parked,
    std::span<const ParkingContinuation> continuations, const DepartureEdgeCheck& after_edge) {
    if (continuations.empty()) return std::nullopt;
    const std::unordered_set<std::uint32_t> occupied(parked.begin(), parked.end());
    if (occupied.contains(parking)) return std::nullopt;

    const routing::Router::AllowEdge before = [&](std::uint32_t, std::uint32_t to) {
        return !occupied.contains(to);
    };
    for (std::size_t i = 0; i < continuations.size(); ++i) {
        const auto& step = continuations[i];
        // Очередь ждёт освобождения своей цели. Стоянка на другом узле
        // по-прежнему проверяется как возможная блокировка маршрута.
        if (step.waits_for_goal && step.goal == parking) continue;
        // Router фильтрует движение на конечный узел ребра. Старт нужно
        // проверить отдельно, в том числе для шага из одного узла.
        if (occupied.contains(step.from) || occupied.contains(step.goal)) continue;
        const std::span target(&step.goal, 1);
        const routing::Router::AllowEdge after = [&](std::uint32_t edge, std::uint32_t to) {
            return to != parking && before(edge, to) && (!after_edge || after_edge(step, edge));
        };
        if (step.from != parking && step.goal != parking && router.route(step.from, target, after))
            continue;
        // Ранее недоступный путь не был перекрыт этой стоянкой.
        if (router.route(step.from, target, before)) return i;
    }

    return std::nullopt;
}
} // namespace

} // namespace traffic
