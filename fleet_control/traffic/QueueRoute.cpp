#include "traffic/QueueRoute.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RouteTail.hpp"

#include <algorithm>
#include <numeric>

namespace traffic {

Time QueueRoute::Estimate::extra_delay(const Estimate& detour) const {
    // Задержка на объезде уже входит в его прогноз. Считаем только разницу.
    return std::max(Time{}, delay - detour.delay);
}

bool QueueRoute::Estimate::beats(const Estimate& detour, Time left) const {
    // Прогноз не продлевает срок ожидания. При равенстве запаса нет.
    return extra_delay(detour) < left && group.beats(detour.group);
}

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

// Новый резерв уже заменил прежнее направление. Робот может ещё стоять
// на границе. Не сдвигаем reached и не принимаем horizon за разрешение.
bool has_bypass(const QueueRoute& q, const ProtectedRoute& base, const Entry& entry) {
    const auto at = entry.anchor;
    if (at > base.reached || at >= base.edges.size() || entry.edges.empty() ||
        entry.edges.front() >= q.graph.edges.size() || base.edges[at] == entry.edges.front()) return false;
    const auto& original = q.graph.edges[entry.edges.front()];
    if (original.from != base.nodes[at] || original.to == base.nodes[at + 1]) return false;
    return tail_cost(q.graph, q.window, std::span(base.nodes).subspan(at),
                     std::span(base.edges).subspan(at)).has_value();
}

struct Group {
    Paths paths;
    std::size_t self{};
    std::vector<const ProtectedRoute*> departed;
};

std::optional<Group> members(const QueueRoute& q, const ProtectedRoute& wanted) {
    Group group;
    for (const auto& entry : q.order.sequence) {
        if (std::ranges::count(q.order.sequence, entry.robot, &Entry::robot) != 1) return {};
        const auto* base = find_path(q.held, entry);
        if (!base || base->map != q.graph.map_id || base->version != q.graph.version ||
            base->nodes.size() != base->edges.size() + 1 || base->reached > base->edges.size()) return {};
        const bool first = group.paths.empty();
        if (first && !confirmed(q, *base)) return {};
        if (!first && has_bypass(q, *base, entry)) {
            if (entry.robot == wanted.robot || find_path(q.waiting, entry)) return {};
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
    // В исходной очереди было не менее трёх участников. После выдачи
    // независимого объезда могут остаться только лидер и следующий робот.
    if (!group.self) return {};
    return group;
}

bool independent(const DepartureGeometry& scene, const Group& group, const routing::Route& via) {
    for (const auto* base : group.departed) {
        for (const auto& path : group.paths)
            if (!scene.independent(*base, path.robot, path.nodes)) return false;
        if (!scene.independent(*base, group.paths[group.self].robot, via.nodes)) return false;
    }
    return true;
}

// Для каждого общего ребра учитываем путь до него. Задержки разных
// предшественников перекрываются. Складывать их последовательно нельзя.
std::optional<Estimate> estimate(const QueueRoute& q, const Group& group, Time cost,
                                 std::size_t hold_before = 0) {
    const DepartureGeometry scene{q.graph, q.fleet};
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

void select_route(QueueRoute::Decision& result, QueueRoute::Limit limit) {
    using Action = QueueRoute::Action;
    result.available = std::clamp(limit.left, Time{0}, result.budget);
    const auto better = [&](const std::optional<Estimate>& candidate, Time left) {
        return candidate && candidate->beats(result.detour, left);
    };
    if (better(result.approach, result.available)) result.action = Action::Approach;
    else if (better(result.wait, result.available)) result.action = Action::Wait;
    else if (limit.continuing && result.available > 0 && result.bypasses.empty() &&
             better(result.wait, result.budget)) {
        // Пока очередь выполняет прежний план, сохраняем начатое ожидание.
        // При уходе на объезд состав меняется. Старый прогноз больше не применяем.
        result.action = Action::Wait;
        result.kept = true;
    }
}
} // namespace

std::optional<QueueRoute::Decision> QueueRoute::compare(const ProtectedRoute& wanted,
    const routing::Route& via, std::size_t free_edges, const CanHold& can_hold, Limit limit) const {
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
    // При конфликте хотя бы с одним вариантом предыдущая очередь неприменима.
    if (!independent({graph, fleet}, *group, via)) return {};
    const auto straight = direct->drive + direct->penalty;
    const auto alternate = bypass->drive + bypass->penalty;
    Decision result{};
    for (const auto* base : group->departed) result.bypasses.push_back(base->key);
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
    select_route(result, limit);
    return result;
}
} // namespace traffic
