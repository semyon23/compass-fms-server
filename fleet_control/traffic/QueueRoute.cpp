#include "traffic/QueueRoute.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RouteTail.hpp"

#include <algorithm>
#include <numeric>

namespace traffic {

GateResult checked_approach(const Graph& graph, std::span<const TrafficOccupant> fleet,
    std::span<const ProtectedRoute> held, const ProtectedRoute& path, std::size_t count) {
    if (!count || path.reached >= path.edges.size() || count >= path.edges.size() - path.reached ||
        path.nodes.size() != path.edges.size() + 1) return {};
    auto prefix = path;
    prefix.edges.resize(path.reached + count);
    prefix.nodes.resize(prefix.edges.size() + 1);
    prefix.terminal_parking = false;
    return FixedRouteGate{}.check(graph, fleet, held, prefix);
}

namespace {
using Estimate = QueueRoute::Estimate;
using Paths = std::vector<StoppedPassage>;
using Entry = DepartureOrder::Entry;

const ProtectedRoute* find_path(std::span<const ProtectedRoute> routes, const Entry& entry) {
    const auto it = std::ranges::find(routes, entry.robot, &ProtectedRoute::robot);
    return it != routes.end() && it->key == entry.key ? &*it : nullptr;
}

bool confirmed(const QueueRoute& scene, const ProtectedRoute& head) {
    const auto& order = scene.order;
    const auto& state = scene.motion;
    return order.checked_exits && order.revision && order.issued(head) && state.fresh &&
        state.moving_order == DetourOrder{order.version, order.revision} &&
        state.progress && state.progress->confirmed_edges >= head.edges.size() - head.reached &&
        state.confirmed_exit_edges >= head.edges.size() - head.reached;
}

// Участник уже свернул на другой путь. Не учитываем его старый horizon.
// При пересечении с действующей base нужен новый расчёт всей группы.
bool left_queue(const ProtectedRoute& base, const Entry& entry) {
    return base.reached > entry.anchor && base.reached <= base.edges.size() &&
        base.nodes.size() == base.edges.size() + 1 && !entry.edges.empty() &&
        base.edges[entry.anchor] != entry.edges.front();
}

struct Group {
    Paths paths;
    std::size_t self{};
    std::vector<const ProtectedRoute*> departed;
};

std::optional<Group> members(const QueueRoute& q, const ProtectedRoute& wanted) {
    Group group;
    for (const auto& entry : q.order.sequence) {
        const auto* base = find_path(q.held, entry);
        if (!base || base->map != q.graph.map_id || base->version != q.graph.version ||
            base->nodes.size() != base->edges.size() + 1 || base->reached > base->edges.size()) return {};
        const bool first = group.paths.empty();
        if (first && !confirmed(q, *base)) return {};
        if (!first && left_queue(*base, entry)) {
            group.departed.push_back(base);
            continue;
        }
        const auto* path = first ? base : find_path(q.waiting, entry);
        if (!path || !entry.matches(*path) || path->map != base->map || path->version != base->version ||
            std::ranges::find(group.paths, entry.robot, &StoppedPassage::robot) != group.paths.end()) return {};
        if (!first && (base->reached != entry.anchor || base->edges.size() != entry.anchor ||
            path->reached != entry.anchor ||
            !std::ranges::equal(std::span(path->nodes).first(base->nodes.size()), base->nodes) ||
            !std::ranges::equal(std::span(path->edges).first(entry.anchor), base->edges))) return {};
        const bool self = path->robot == wanted.robot;
        if (self && *path != wanted) return {};
        if (self) group.self = group.paths.size();
        const auto end = self ? path->edges.size() : entry.anchor + entry.edges.size();
        const auto nodes = std::span(path->nodes).subspan(path->reached, end - path->reached + 1);
        const auto edges = std::span(path->edges).subspan(path->reached, end - path->reached);
        if (!tail_cost(q.graph, q.window, nodes, edges)) return {};
        group.paths.push_back({.nodes=nodes, .ready=true, .edges=edges, .robot=path->robot});
    }
    if (!group.self || group.paths.size() < 3) return {};
    return group;
}

bool independent(const DepartureGeometry& scene, const Group& group) {
    for (const auto* base : group.departed) {
        const auto nodes = std::span(base->nodes).subspan(base->reached);
        for (const auto& path : group.paths)
            if (scene.clear_after(base->robot, nodes, path.robot, path.nodes) != 0) return false;
    }
    return true;
}

// Для каждого общего ребра учитываем путь до него. Задержки разных
// предшественников перекрываются. Складывать их последовательно нельзя.
std::optional<Estimate> estimate(const QueueRoute& q, const Group& group, Time cost,
                                 std::size_t hold_before = 0) {
    const DepartureGeometry scene{q.graph, q.fleet};
    if (!independent(scene, group)) return {};
    DepartureSchedule plan{};
    const auto& paths = group.paths;
    std::vector<std::size_t> order(paths.size());
    std::iota(order.begin(), order.end(), 0);
    const auto travel = hold_before
        ? q.window.remaining_time(paths[group.self].edges.first(hold_before), {0, 1.}) : 0;
    for (auto i : order) {
        const auto& path = paths[i];
        plan.drive[i] = i == group.self ? cost : q.window.remaining_time(path.edges, {0, 1.});
        for (std::size_t j = 0; j < i; ++j) {
            departure_gap(q.window, scene, paths[j], path, plan.release[j][i], plan.approach[j][i]);
            if (i != group.self || !hold_before) continue;
            // При ожидании на месте нельзя зачесть путь до свободной точки дважды.
            plan.approach[j][i] -= std::min(plan.approach[j][i], travel);
        }
    }
    DepartureSchedule::Times start;
    const auto [finish, wait] = plan.evaluate(order, start);
    if (finish >= kForever || wait >= kForever) return {};
    return Estimate{{finish, wait}, start[group.self]};
}

bool leaves_exits(const DepartureGeometry& scene, const Group& group, std::size_t offset) {
    const auto& path = group.paths[group.self];
    // Неподвижный корпус занимает одну и ту же точку от начала до конца проверки.
    const std::array stop{path.nodes[offset], path.nodes[offset]};
    for (const auto& peer : group.paths)
        if (peer.robot != path.robot && scene.clear_after(path.robot, stop, peer.robot, peer.nodes) != 0)
            return false;
    return true;
}

std::size_t approach(const QueueRoute& q, const Group& group, const ProtectedRoute& path,
                     std::size_t free, const QueueRoute::CanHold& can_hold) {
    for (auto count = free; count > 0; --count) {
        if (q.window.is_junction(path.nodes[path.reached + count]) || !can_hold(count) ||
            !leaves_exits({q.graph, q.fleet}, group, count)) continue;
        const auto gate = checked_approach(q.graph, q.fleet, q.held, path, count);
        if (gate.granted && gate.released_nodes == path.reached + count + 1) return count;
    }
    return 0;
}
} // namespace

std::optional<QueueRoute::Decision> QueueRoute::compare(const ProtectedRoute& wanted,
    const routing::Route& via, std::size_t free_edges, const CanHold& can_hold) const {
    if (order.sequence.size() > max_passage_group || !can_hold || wanted.reached >= wanted.edges.size() ||
        free_edges >= wanted.edges.size() - wanted.reached) return {};
    auto group = members(*this, wanted);
    if (!group) return {};
    auto& self = group->paths[group->self];
    // Владелец должен уже иметь выход за первым занятым узлом.
    const auto head = group->paths.front().nodes;
    const auto blocked = self.nodes[free_edges + 1];
    if (std::ranges::find(head, blocked) == head.end() || head.back() == blocked) return {};
    const auto direct = tail_cost(graph, window, self.nodes, self.edges);
    const auto bypass = tail_cost(graph, window, via.nodes, via.edges);
    if (!direct || !bypass || via.nodes.front() != self.nodes.front() || via.nodes.back() != self.nodes.back()) return {};
    const auto straight = direct->drive + direct->penalty;
    const auto alternate = bypass->drive + bypass->penalty;
    Decision result{};
    result.advance = approach(*this, *group, wanted, free_edges, can_hold);
    if (result.advance) result.approach = estimate(*this, *group, straight);
    if (!window.is_junction(self.nodes.front()) && can_hold(0) && leaves_exits({graph, fleet}, *group, 0))
        result.wait = estimate(*this, *group, straight, result.advance);

    // Объезд сверяем до той же цели. Чужие выезды остаются прежними.
    self.nodes = via.nodes;
    self.edges = via.edges;
    const auto other = estimate(*this, *group, alternate);
    if (!other) return {};
    result.detour = *other;
    result.budget = std::clamp(alternate - straight, Time{0}, GroupTurn::max_wait);
    const auto better = [&](const std::optional<Estimate>& candidate) {
        return candidate && candidate->delay < result.budget && candidate->group.beats(other->group);
    };
    if (better(result.approach)) result.action = Action::Approach;
    else if (better(result.wait)) result.action = Action::Wait;
    return result;
}
} // namespace traffic
