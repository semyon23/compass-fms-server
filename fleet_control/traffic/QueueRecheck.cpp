#include "traffic/QueueRecheck.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RouteTail.hpp"

namespace traffic {
namespace {
using Path = ProtectedRoute;

bool usable(const Path& p) {
    return p.reached < p.edges.size() && p.nodes.size() == p.edges.size() + 1;
}

// Проверяем выезд из общего участка. Занятость за выездом
// не запрещает подъезд. До следующей выдачи этот путь остаётся horizon.
std::size_t exit_length(const QueueRecheck& q, std::span<const StoppedPassage> paths,
                        const Path& p, const QueueRecheck::CanStop& can_stop) {
    const DepartureGeometry geometry{q.graph, q.fleet};
    const auto nodes = std::span(p.nodes).subspan(p.reached);
    std::size_t first = 1;
    for (const auto& peer : paths) {
        if (p.robot == peer.robot) continue;
        const auto clear = geometry.clear_after(p.robot, nodes, peer.robot, peer.nodes);
        if (!clear) return 0;
        first = std::max(first, *clear);
    }
    for (auto i = first; i < nodes.size(); ++i)
        if (!q.window.is_junction(nodes[i]) && can_stop(p, p.reached + i)) return i;
    return 0;
}

// Меняем только копию для прогноза. Конец base лидера остаётся занят.
// Проверка реального подъезда в QueueRoute использует исходные резервы.
bool exits_after_leader(const QueueRecheck& q, const Path& leader,
                        std::span<const ReadyPassage> stopped, std::vector<StoppedPassage>& paths,
                        const QueueRecheck::CanStop& can_stop) {
    std::vector<Path> bases(q.held.begin(), q.held.end());
    std::vector<TrafficOccupant> fleet(q.fleet.begin(), q.fleet.end());
    const auto base = std::ranges::find(bases, leader.robot, &Path::robot);
    const auto body = std::ranges::find(fleet, leader.robot, &TrafficOccupant::robot);
    if (base == bases.end() || *base != leader || body == fleet.end() || body->map != leader.map)
        return false;
    base->nodes = {leader.nodes.back()};
    base->edges.clear();
    base->reached = 0;
    body->node = q.graph.nodes[leader.nodes.back()].id;
    body->pose.reset();
    body->stationary = true;
    // Сначала находим все границы на одних и тех же полных путях.
    std::array<std::size_t, max_passage_group> exits{};
    for (std::size_t i = 0; i < stopped.size(); ++i) {
        auto path = stopped[i].path;
        const auto count = exit_length(q, paths, path, can_stop);
        if (!count) return false;
        exits[i] = count;
        if (path.reached + count < path.edges.size()) path.terminal_parking = false;
        path.edges.resize(path.reached + count);
        path.nodes.resize(path.edges.size() + 1);
        const auto gate = FixedRouteGate{}.check(q.graph, fleet, bases, path);
        if (!gate.granted || gate.released_nodes != path.nodes.size()) return false;
    }
    for (std::size_t i = 0; i < stopped.size(); ++i) {
        auto& path = paths[i + 1];
        path.edges = path.edges.first(exits[i]);
        path.nodes = path.nodes.first(exits[i] + 1);
    }
    return true;
}

DepartureOrder::Entry entry(const Path& path, const StoppedPassage& part) {
    return {path.robot, path.key, path.reached, {part.edges.begin(), part.edges.end()}};
}
} // namespace

bool QueueRecheck::shares_lane(const Path& leader, const Path& path) {
    if (!usable(leader) || !usable(path) || path.robot == leader.robot ||
        path.map != leader.map || path.version != leader.version) return false;
    const auto nodes = std::span(leader.nodes).subspan(leader.reached);
    for (auto i = path.reached; i < path.edges.size(); ++i) {
        const auto a = path.nodes[i], b = path.nodes[i + 1];
        if (std::ranges::adjacent_find(nodes, [=](auto x, auto y) {
            return (x == a && y == b) || (x == b && y == a);
        }) != nodes.end()) return true;
    }
    return false;
}

std::optional<DepartureOrder> QueueRecheck::predict(const Path& leader, std::uint32_t revision,
    std::uint64_t epoch, std::span<const ReadyPassage> stopped,
    const CanStop& can_stop) const {
    if (!revision || stopped.size() < 2 || stopped.size() >= max_passage_group ||
        leader.map != graph.map_id || leader.version != graph.version || !usable(leader)) return {};

    std::vector<StoppedPassage> paths;
    const auto add = [&](const Path& p) {
        const auto nodes = std::span(p.nodes).subspan(p.reached);
        const auto edges = std::span(p.edges).subspan(p.reached);
        if (!tail_cost(graph, window, nodes, edges)) return false;
        paths.push_back({.nodes=nodes, .ready=true, .edges=edges, .robot=p.robot});
        return true;
    };
    if (!add(leader)) return {};
    std::vector<PassageTiming> bids;
    for (const auto& member : stopped) {
        const auto& p = member.path;
        if (!shares_lane(leader, p) || std::ranges::find(paths, p.robot, &StoppedPassage::robot) != paths.end() ||
            !add(p)) return {};
        bids.push_back({0, 0, member.rank, true, member.credit});
    }
    if (!can_stop || !exits_after_leader(*this, leader, stopped, paths, can_stop)) return {};
    const auto schedule = departure_schedule(window, {graph, fleet}, paths, DepartureScope::CheckedPath);
    if (!schedule) return {};

    // Переставляем только ожидающих. Лидер уже получил разрешение.
    std::vector<std::size_t> selected;
    const auto score = [&](std::span<const std::size_t> tail) {
        std::array<std::size_t, max_passage_group> order{};
        for (std::size_t i = 0; i < tail.size(); ++i) order[i + 1] = tail[i] + 1;
        return (*schedule)(std::span(order).first(paths.size()));
    };
    if (!rank_passage_orders(bids, score, &selected)) return {};
    // Для сравнения между State храним всю выданную base лидера.
    // Для расчёта времени выше используем только ещё не пройденные рёбра.
    DepartureOrder result{.map=leader.map, .version=leader.version, .revision=revision,
                          .epoch=epoch, .checked_exits=true};
    result.sequence.push_back({leader.robot, leader.key, 0, leader.edges});
    for (auto i : selected) result.sequence.push_back(entry(stopped[i].path, paths[i + 1]));
    return result;
}
} // namespace traffic
