#include "missions/following/FollowingRelease.hpp"
#include "missions/following/FollowingReview.hpp"
#include "traffic/RouteTail.hpp"

#include <algorithm>

namespace traffic {
namespace {
using State = FollowingQueue::State;
using Direction = FollowingQueue::Direction;

// Обе base должны принадлежать тому же снимку. По старой цепочке ехать нельзя.
bool same_bases(const FollowingRelease& in) {
    const auto& path = in.path;
    const auto& link = in.leader;
    const auto self = std::ranges::find(in.held, path.robot, &ProtectedRoute::robot);
    if (self == in.held.end() || self->key != path.key || self->map != path.map ||
        self->version != path.version || self->reached != path.reached ||
        self->edges.size() != path.reached || self->nodes.size() != path.reached + 1 ||
        !std::equal(self->nodes.begin(), self->nodes.end(), path.nodes.begin()) ||
        !std::equal(self->edges.begin(), self->edges.end(), path.edges.begin())) return false;

    const auto base = std::ranges::find(in.held, link.robot, &ProtectedRoute::robot);
    const auto next = path.reached + link.free_edges + 1;
    if (base == in.held.end() || base->key != link.key || base->nodes.size() != base->edges.size() + 1 ||
        base->reached >= base->edges.size() || !follows_at(path, next, *base) ||
        path.edges[next - 1] != base->edges[base->reached - 1] ||
        base->nodes[base->reached + 1] == path.nodes[next - 1]) return false;

    if (base->terminal_parking &&
        std::ranges::contains(std::span(path.nodes).subspan(path.reached), base->nodes.back())) return false;

    const auto owner = std::ranges::find(in.fleet, link.robot, &TrafficOccupant::robot);
    if (owner == in.fleet.end() || !owner->has_mission || owner->map != path.map ||
        owner->node != link.occupied || in.graph.find_node(owner->node) != path.nodes[next] ||
        (!owner->pose && owner->radius.value_or(0) > 0) ||
        (owner->pose && owner->pose->sequence != 2 * base->reached)) return false;

    const auto exit = in.graph.find_node(link.recheck_at);
    return exit && std::ranges::contains(std::span(base->nodes).subspan(base->reached + 1), *exit);
}
} // namespace

GateResult FollowingRelease::propose(const Test& stop, const Test& opposing) const {
    const auto at = path.reached;
    if (!stop || !opposing || path.key.empty() || path.map != graph.map_id || path.version != graph.version ||
        path.nodes.size() != path.edges.size() + 1 || at >= path.edges.size() ||
        leader.robot == path.robot || leader.key.empty() || leader.state != State::Moving ||
        leader.direction != Direction::Same || leader.recheck_at.empty() ||
        leader.occupied != leader.progress || leader.occupied != leader.target ||
        !leader.free_edges || leader.free_edges >= path.edges.size() - at || !same_bases(*this)) return {};

    // Встречная заявка на выезде исключает и остановку перед этим ребром.
    auto clear = std::min(leader.free_edges, GrantWindow::intersection_lookahead);
    for (std::size_t edge = 0; edge <= clear; ++edge) {
        if (!opposing(at + edge)) continue;
        if (edge < 2) return {};
        clear = edge - 1;
        break;
    }

    // Въезд на перекрёсток и выезд с него проверяем как один участок.
    const auto nodes = std::span(path.nodes).subspan(at);
    const auto safe = [&](std::size_t i) { return !window.is_junction(nodes[i]) && stop(at + i); };
    auto end = window.junction_end(nodes.first(1), nodes, clear, false, safe);
    if (!end) {
        const auto edges = std::span(path.edges).subspan(at, clear);
        end = window.limit(nodes.first(clear + 1), edges, 0, [](auto) { return true; },
            [&](auto i) { return !window.inside_corridor(nodes[i]) && safe(i); });
    }
    // Повторно проверяем габариты и все резервы, включая третьих роботов.
    return FollowingReview::approach(graph, fleet, held, path, *end);
}

bool FollowingRelease::can_sync(const RouteContinuation& selected, const routing::Route& via,
                                const FollowingQueue::Link& leader) {
    if (leader.state != State::OutOfSync || !leader.adjacent_update ||
        selected.action != RouteContinuation::Action::ReplaceTail || !selected.waiting_for.empty() ||
        !selected.shortcut || via.edges.empty() || selected.offered_edges != via.edges ||
        selected.shortcut->edges != via.edges || selected.shortcut->nodes != via.nodes ||
        !selected.passage || selected.passage->selected != 1 || selected.passage->options.size() != 2)
        return false;
    const auto& direct = selected.passage->options.front();
    const auto& detour = selected.passage->options.back();
    return direct.result == PassageOption::Result::UnknownExit && direct.blocker == leader.robot &&
        detour.result == PassageOption::Result::Drive && direct.delayed.empty() && detour.delayed.empty();
}
} // namespace traffic
