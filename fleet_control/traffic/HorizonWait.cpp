#include "traffic/HorizonWait.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/QueueRoute.hpp"
#include "traffic/RouteTail.hpp"

namespace traffic {
namespace {
using Nodes = std::span<const std::uint32_t>;

bool confirmed(const ProtectedRoute& base, const ProtectedRoute& path, const DetourObservation& motion) {
    // Для этой проверки не нужен прогноз скорости. Нужен State именно этой base.
    return base.key == path.key && base.map == path.map && base.version == path.version &&
           base.reached == path.reached && base.reached < base.edges.size() &&
           base.nodes.size() == base.edges.size() + 1 && motion.moving_order &&
           motion.moving_order->map_version == base.version &&
           motion.confirmed_exit_edges == base.edges.size() - base.reached &&
           path.nodes.size() >= base.nodes.size() && path.edges.size() >= base.edges.size() &&
           std::equal(base.nodes.begin(), base.nodes.end(), path.nodes.begin()) &&
           std::equal(base.edges.begin(), base.edges.end(), path.edges.begin());
}

// За концом чужой base должна оставаться ещё одна точка до общего проезда.
// Это запас места, а не обещание, что робот успеет проехать за заданное время.
bool has_approach(const HorizonWait& s, const ProtectedRoute& path, const ProtectedRoute& base,
                  std::size_t crossing, Nodes exit) {
    const DepartureGeometry geometry{s.graph, s.fleet};
    for (auto i = base.nodes.size(); i < crossing; ++i) {
        if (s.window.is_junction(path.nodes[i])) continue;
        const auto prefix = Nodes(path.nodes).subspan(path.reached, i + 1 - path.reached);
        if (geometry.clear_after(path.robot, prefix, s.here.robot, exit) != 0) return false;
        const auto gate = checked_approach(s.graph, s.fleet, s.held, path, i - path.reached);
        return gate.granted && gate.released_nodes == i + 1;
    }
    return false;
}

bool can_leave(const HorizonWait& s, const ProtectedRoute& peer, const routing::Route& via,
               std::size_t count) {
    if (!count || count > via.edges.size() || via.nodes.size() != via.edges.size() + 1 ||
        via.nodes.front() != s.here.nodes.back())
        return false;
    const auto nodes = Nodes(via.nodes).first(count + 1);
    const auto edges = std::span(via.edges).first(count);
    if (!tail_cost(s.graph, s.window, nodes, edges) || s.window.is_junction(nodes.back()) ||
        !s.claims.can_wait(s.here.map, s.graph.nodes[nodes.back()].id, s.here.robot))
        return false;

    // Конец проверенного объезда должен освободить путь соседа с учётом габаритов.
    const DepartureGeometry geometry{s.graph, s.fleet};
    if (!geometry.clear_after(s.here.robot, nodes, peer.robot, Nodes(peer.nodes).subspan(peer.reached)))
        return false;
    auto escape = s.here;
    escape.nodes.insert(escape.nodes.end(), nodes.begin() + 1, nodes.end());
    escape.edges.insert(escape.edges.end(), edges.begin(), edges.end());
    const auto gate = FixedRouteGate{}.check(s.graph, s.fleet, s.held, escape);
    return gate.granted && gate.released_nodes == escape.nodes.size();
}
} // namespace

std::string_view HorizonWait::reason(Result value) {
    switch (value) {
    case Result::Clear: return "clear";
    case Result::Claim: return "claim";
    case Result::Unconfirmed: return "unconfirmed";
    case Result::LastApproach: return "last_approach";
    case Result::NoExit: return "no_exit";
    }
    return "unknown";
}

std::string_view HorizonWait::claimant() const {
    if (here.map != graph.map_id || here.version != graph.version ||
        here.nodes.size() != here.edges.size() + 1 || here.reached != here.edges.size() ||
        here.nodes.back() >= graph.nodes.size() || window.is_junction(here.nodes.back()))
        return {};
    const auto& node = graph.nodes[here.nodes.back()].id;
    const auto owners = claims.other_owners(here.map, node, here.robot);
    if (!owners || (*owners)[0].empty() == (*owners)[1].empty()) return {};
    const auto peer = (*owners)[0].empty() ? (*owners)[1] : (*owners)[0];
    // Подтверждённая или уже отправленная замена пути остаётся защищённой.
    return claims.can_wait(here.map, node, here.robot, peer) ? peer : std::string_view{};
}

HorizonWait::Result HorizonWait::check(const ProtectedRoute& path, const DetourObservation& motion,
                                       const routing::Route& via, std::size_t exit_edges) const {
    if (path.robot.empty() || path.robot != claimant()) return Result::Claim;
    const auto base = std::ranges::find(held, path.robot, &ProtectedRoute::robot);
    if (base == held.end() || base->map != graph.map_id || base->version != graph.version ||
        !confirmed(*base, path, motion) || !tail_cost(graph, window, path.nodes, path.edges))
        return Result::Unconfirmed;

    const auto tail = Nodes(path.nodes).subspan(base->nodes.size());
    const auto at = std::ranges::find(tail, here.nodes.back());
    if (at == tail.end() || at + 1 == tail.end() || std::find(at + 1, tail.end(), *at) != tail.end())
        return Result::Claim;
    const auto i = base->nodes.size() + static_cast<std::size_t>(at - tail.begin());
    if (!claims.only_followers(here.map, graph.nodes[*at].id, graph.nodes[path.nodes[i - 1]].id, here.robot,
                               graph.nodes[path.nodes[i + 1]].id))
        return Result::Claim;
    if (!can_leave(*this, path, via, exit_edges)) return Result::NoExit;
    const auto exit = Nodes(via.nodes).first(exit_edges + 1);
    if (!DepartureGeometry{graph, fleet}.independent(*base, here.robot, exit)) return Result::NoExit;
    return has_approach(*this, path, *base, i, exit) ? Result::Clear : Result::LastApproach;
}
} // namespace traffic
