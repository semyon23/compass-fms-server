#include "missions/following/RouteRequest.hpp"
#include "traffic/ClearBeforeDetour.hpp"
#include "traffic/GroupDetour.hpp"

#include <algorithm>

namespace traffic {
namespace {
using Link = FollowingQueue::Link;
using State = FollowingQueue::State;
using Nodes = std::span<const std::uint32_t>;

// Повторное сообщение может сохранить прежнее ожидание только для того же выезда.
bool same_wait(const ProtectedRoute& path, const ProtectedRoute& owner, const Link& link,
               const DetourWait& wait) {
    return wait.confirmed_exit && !wait.queue && !wait.parallel_exit &&
        wait.route_key == path.key && wait.blocker == owner.robot && wait.blocker_key == owner.key &&
        (!wait.blocker_order || *wait.blocker_order == DetourOrder{owner.version, link.revision});
}

bool boundary_sync(const ProtectedRoute& path, const ProtectedRoute& owner,
                   const Link& link, const DetourWait& wait) {
    if (owner.edges.empty() || !same_wait(path, owner, link, wait) || wait.fork_exit) return false;
    const auto last = owner.edges.size() - 1;
    const auto next = path.reached + 1;
    // У роботов могут быть разные въезды. Проверяем общее ребро выезда
    // по направлению и номеру прохода, даже если прогресс пришёл первым.
    return wait.blocker_reached == last && owner.reached >= last && next < path.edges.size() &&
        path.nodes[next] == owner.nodes[last] && path.nodes[next + 1] == owner.nodes.back() &&
        path.edges[next] == owner.edges[last] && owner.nodes.back() != path.nodes[path.reached];
}

bool awaiting_release(const RouteRequest& request, const Link& link,
                      const ProtectedRoute& owner, const DetourWait& wait) {
    const auto& path = request.path;
    return same_wait(path, owner, link, wait) && wait.blocker_reached == owner.reached &&
        owner.reached + 1 == owner.edges.size() && owner.nodes[owner.reached] == path.nodes[path.reached + 1] &&
        owner.nodes.back() != path.nodes[path.reached] && owner.nodes.back() != owner.nodes[owner.reached] &&
        link.occupied == request.graph.nodes.at(owner.nodes.back()).id;
}

// Встречная заявка может пройти за владельцем резерва. Не задерживаем её
// у нашей точки ожидания и не выбираем за группу другое направление.
bool same_exit(const ProtectedRoute& path, const ProtectedRoute& peer, Nodes passage) {
    if (peer.map != path.map || peer.version != path.version || peer.robot == path.robot ||
        peer.reached >= peer.nodes.size() || peer.nodes.size() != peer.edges.size() + 1) return false;
    const auto tail = Nodes(peer.nodes).subspan(peer.reached);
    // Поздний повтор перекрёстка в петле не доказывает направление первого въезда.
    const auto first = std::ranges::find(tail, passage[1]);
    return first != tail.end() && first != tail.begin() && first + 1 != tail.end() &&
        *(first - 1) == passage.front() && *(first + 1) == passage.back() &&
        !std::ranges::contains(tail, path.nodes[path.reached]);
}
} // namespace

RouteRequest::Check RouteRequest::before_turn(
    const Link& link, const DetourTiming& timing, std::span<const ReadyPassage> opposing) const {
    const auto at = path.reached;
    if (!at || at >= path.edges.size() || path.nodes.size() != path.edges.size() + 1 ||
        path.nodes[at + 1] >= graph.nodes.size() ||
        path.map != graph.map_id || path.version != graph.version || path.robot == link.robot ||
        link.key.empty() || link.free_edges || link.target != graph.nodes.at(path.nodes[at + 1]).id ||
        via.nodes.size() < 2 || via.nodes[0] != path.nodes[at] || via.nodes[1] != path.nodes[at - 1]) return {};

    const auto it = std::ranges::find(held, link.robot, &ProtectedRoute::robot);
    if (it == held.end() || it->key != link.key || it->map != path.map || it->version != path.version ||
        it->nodes.size() != it->edges.size() + 1 || it->reached >= it->nodes.size() ||
        it->nodes[it->reached] >= graph.nodes.size() || it->nodes.back() >= graph.nodes.size() ||
        link.progress != graph.nodes.at(it->nodes[it->reached]).id) return {};
    const auto& owner = *it;
    if (link.state == State::OutOfSync && link.boundary_update && opposing.empty() && timing.waiting &&
        boundary_sync(path, owner, link, *timing.waiting)) return {Reason::BoundarySync};
    if (owner.reached == owner.edges.size()) return {};
    if (link.state == State::OutOfSync && link.final_update && opposing.empty() && timing.waiting &&
        timing.waiting->until > timing.tick && awaiting_release(*this, link, owner, *timing.waiting))
        return {Reason::Release};

    // Для сверки нужны тот же въезд и выезд. Все встречные заявки проверяем
    // заново даже в том проходе, когда робот ещё подтверждает продление.
    const auto& window = timing.planner.grant_window;
    const auto crossing = path.nodes[at + 1];
    const bool extending = link.extending && (link.state == State::Pending || link.state == State::OutOfSync);
    const bool arriving = link.arriving && link.state == State::Stopped;
    if ((!extending && link.direction != FollowingQueue::Direction::Other) ||
        link.occupied != link.progress || !window.is_junction(crossing)) return {};
    const auto i = owner.reached;
    const auto entry = owner.nodes[i] == crossing ? i : i + 1;
    const auto end = entry + 1;
    if (end >= owner.nodes.size() || !entry || owner.nodes[entry] != crossing ||
        owner.nodes[end] >= graph.nodes.size() || owner.nodes[end] == path.nodes[at] ||
        owner.nodes[end] == owner.nodes[entry - 1]) return {};
    // Когда оба въехали по одному ребру, действует обычное попутное ожидание.
    if (extending && i == entry && owner.edges[entry - 1] == path.edges[at]) return {};
    const auto passage = Nodes(owner.nodes).subspan(entry - 1, 3);
    // Номера рёбер имеют смысл только на проверенном участке этой карты.
    for (auto k : {entry - 1, entry}) {
        if (owner.edges[k] >= graph.edges.size()) return {};
        const auto& edge = graph.edges[owner.edges[k]];
        if (edge.from != owner.nodes[k] || edge.to != owner.nodes[k + 1]) return {};
    }
    for (const auto& peer : opposing)
        if (!same_exit(path, peer.path, passage)) return {};

    const Passage identity{owner.robot, owner.map, entry, owner.edges[entry - 1], owner.edges[entry]};
    if (extending || (arriving && i == entry && end == owner.edges.size()))
        return {Reason::CrossingSync, 0, false, identity, owner.nodes.size()};

    // Только подтверждённое движение позволяет впервые выбрать ожидание.
    if (link.state != State::Moving || !link.has_exit || !timing.observe ||
        graph.nodes.at(owner.nodes[end]).id != link.recheck_at) return {};
    const auto motion = timing.observe(owner);
    if (!motion.moving_order || *motion.moving_order != DetourOrder{owner.version, link.revision} ||
        motion.confirmed_exit_edges != owner.edges.size() - i) return {};
    // При редком State берём всю длину от последнего подтверждённого узла.
    const auto incoming = motion.fresh && motion.progress ? motion.progress->incoming_remaining : 0;
    if (incoming < 0 || incoming > DetourTiming::max_exit_wait) return {};
    const auto drive = window.remaining_time(std::span(owner.edges).subspan(i, end - i), {0, 1.0, incoming});
    constexpr auto margin = DetourTiming::limits.release_margin;
    if (drive <= 0 || drive > DetourTiming::max_exit_wait - margin) return {};

    // На копии снимаем только конфликт с владельцем. Все остальные base,
    // стоящие роботы и габариты остаются. Для выдачи понадобится реальный снимок.
    const DepartureGeometry geometry{graph, fleet};
    if (geometry.clear_after(owner.robot, Nodes(owner.nodes).subspan(i),
                             path.robot, Nodes(path.nodes).subspan(at)) != end - i) return {};
    return {Reason::Crossing, drive + margin, clear_after_exit(graph, fleet, held, path, owner),
            identity, owner.nodes.size()};
}
} // namespace traffic
