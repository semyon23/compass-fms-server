#include "missions/FollowingReview.hpp"
#include "traffic/RouteTail.hpp"

#include <algorithm>

namespace traffic {
namespace {
using Input = FollowingReview::Input;
using Choice = FollowingReview::Choice;
using Action = FollowingReview::Action;
using State = FollowingQueue::State;
using Direction = FollowingQueue::Direction;

// Оба варианта должны начинаться на границе base и вести к одной цели.
bool compare(const Input& in, Choice& out) {
    const auto& path = in.wanted;
    const auto& via = in.detour;
    if (path.key.empty() || path.map != in.graph.map_id || path.version != in.graph.version ||
        path.reached >= path.edges.size() || path.nodes.size() != path.edges.size() + 1 ||
        via.nodes.empty() || via.nodes.front() != path.nodes[path.reached] ||
        via.nodes.back() != path.nodes.back()) return false;
    const auto direct = tail_cost(in.graph, in.window, std::span(path.nodes).subspan(path.reached),
                                  std::span(path.edges).subspan(path.reached));
    const auto detour = tail_cost(in.graph, in.window, via.nodes, via.edges);
    if (!direct || !detour) return false;
    out.direct_ms = direct->drive + direct->penalty;
    out.detour_ms = detour->drive + detour->penalty;
    return out.detour_ms > out.direct_ms;
}

bool exit_confirmed(std::span<const FollowingQueue::Link> chain) {
    // Последним может быть и пересекающий робот. У него уже есть выезд на base.
    if (chain.front().direction != Direction::Same || chain.back().state != State::Moving ||
        chain.back().recheck_at.empty()) return false;
    return std::ranges::all_of(chain.first(chain.size() - 1), [](const auto& link) {
        return link.state == State::WaitingBase && link.direction == Direction::Same;
    });
}

bool common_approach(const Input& in) {
    const auto& path = in.wanted;
    const auto i = path.reached;
    return in.safe_approach && in.chain.front().free_edges && i + 1 < path.edges.size() &&
        path.edges[i] == in.detour.edges.front() && !in.window.is_junction(path.nodes[i + 1]);
}
} // namespace

bool FollowingReview::same_boundary(const ProtectedRoute& route) const {
    return limit_ && limit_->key == route.key && limit_->version == route.version &&
        route.reached <= limit_->boundary;
}

GateResult FollowingReview::approach(const Graph& graph, std::span<const TrafficOccupant> fleet,
    std::span<const ProtectedRoute> held, const ProtectedRoute& path, std::size_t count) {
    if (!count || path.reached >= path.edges.size() || count >= path.edges.size() - path.reached ||
        path.nodes.size() != path.edges.size() + 1) return {};
    auto prefix = path;
    prefix.edges.resize(path.reached + count);
    prefix.nodes.resize(prefix.edges.size() + 1);
    prefix.terminal_parking = false;
    return FixedRouteGate{}.check(graph, fleet, held, prefix);
}

bool FollowingReview::expired(const ProtectedRoute& path, Tick now) const {
    return same_boundary(path) && now >= limit_->until;
}

bool FollowingReview::handover(const Input& in) const {
    if (!same_boundary(in.wanted) || in.chain.size() != 1) return false;
    const auto& head = in.chain.front();
    if (head.key.empty() || limit_->leader != head.key) return false;
    if (head.state == State::WaitingBase || head.state == State::Pending) return true;

    // Лидер принял следующую base на месте. Ждём начало движения в пределах
    // прежнего срока. Остановка в пути или пауза сюда не попадает.
    return head.state == State::Stopped && head.direction == Direction::Same && head.has_exit &&
        !limit_->waiting_node.empty() && head.occupied == limit_->waiting_node &&
        head.revision > limit_->revision && head.revision - limit_->revision == 1;
}

FollowingReview::Choice FollowingReview::choose(const Input& in) {
    using namespace std::chrono;
    Choice out;
    if (in.chain.empty() || !compare(in, out)) return out;
    const auto& head = in.chain.front();
    const auto& last = in.chain.back();
    const bool exiting = exit_confirmed(in.chain);
    const bool syncing = last.state == State::OutOfSync && last.adjacent_update;
    if (!exiting && !syncing && !handover(in)) return out;
    const bool released = exiting && head.state == State::Moving && in.safe_approach &&
        in.released_edges && in.released_edges <= head.free_edges &&
        in.released_edges < in.wanted.edges.size() - in.wanted.reached;
    const bool approach = released || (exiting && !in.released_edges && common_approach(in));
    if (!in.safe_here && !approach) return out;

    // Время до появления объезда не расходует этот срок. Новый State его не продлевает.
    const auto budget = std::min(out.detour_ms - out.direct_ms, DetourTiming::max_exit_wait);
    const auto end = in.now + milliseconds(budget);
    if (!same_boundary(in.wanted))
        limit_ = Limit{in.wanted.key, in.wanted.version, in.wanted.reached, end, {}, {}, {}, {}};
    auto& limit = *limit_;
    limit.until = std::min(limit.until, end);
    if (in.deadline) limit.until = std::min(limit.until, *in.deadline);
    auto until = limit.until;
    if (!exiting) {
        if (!limit.sync_until) limit.sync_until = in.now + milliseconds(DetourTiming::max_state_review);
        until = std::min(until, *limit.sync_until);
    }
    if (in.now >= until) {
        // Повтор с тем же расхождением не открывает ещё одно окно.
        limit.until = until;
        return out;
    }

    if (exiting) {
        limit.leader = head.key;
        limit.waiting_node = head.state == State::WaitingBase ? head.occupied : std::string{};
        limit.revision = head.revision;
    }
    if (approach) {
        out.edges = released ? in.released_edges : 1;
        limit.boundary = in.wanted.reached + out.edges;
    }
    out.action = approach ? Action::Approach : exiting ? Action::Wait : Action::Sync;
    out.peer = last.robot;
    out.until = until;
    return out;
}
} // namespace traffic
