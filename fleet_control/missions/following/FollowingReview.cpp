#include "missions/following/FollowingReview.hpp"
#include "traffic/RouteTail.hpp"
#include "traffic/QueueRoute.hpp"

#include <algorithm>

namespace traffic {
namespace {
using Input = FollowingReview::Input;
using Choice = FollowingReview::Choice;
using Action = FollowingReview::Action;
using State = FollowingQueue::State;
using Direction = FollowingQueue::Direction;

// Оба варианта должны начинаться на границе base и вести к одной цели.
bool direct_saves_time(const Input& in, Choice& out) {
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
    if (out.direct_ms < out.detour_ms) return true;
    // До расчёта границы известна цена, но ещё нет доступного объезда.
    if (in.detour_available) out.action = Action::Detour;
    return false;
}

bool exit_confirmed(std::span<const FollowingQueue::Link> chain) {
    // Последним может быть и пересекающий робот. У него уже есть выезд на base.
    if (chain.front().direction != Direction::Same || chain.back().state != State::Moving ||
        chain.back().recheck_at.empty()) return false;
    return std::ranges::all_of(chain.first(chain.size() - 1), [](const auto& link) {
        return link.state == State::WaitingBase && link.direction == Direction::Same;
    });
}

std::size_t approach_edges(const Input& in) {
    if (!in.safe_approach) return 0;
    const auto& path = in.wanted;
    const auto i = path.reached;
    const auto& head = in.chain.front();
    if (in.released_edges) {
        if (head.state != State::Moving || in.released_edges > head.free_edges ||
            in.released_edges >= path.edges.size() - i) return 0;
        return in.released_edges;
    }
    // До освобождения пути допустимо только общее ребро перед развилкой.
    if (!head.free_edges || i + 1 >= path.edges.size() || in.detour.edges.empty() ||
        path.edges[i] != in.detour.edges.front() || in.window.is_junction(path.nodes[i + 1])) return 0;
    return 1;
}

FollowingReview::Tick wait_limit(const Input& in, const Choice& costs) {
    const auto budget = std::min(costs.detour_ms - costs.direct_ms, DetourTiming::max_exit_wait);
    const auto end = in.now + std::chrono::milliseconds(budget);
    return in.deadline ? std::min(end, *in.deadline) : end;
}
} // namespace

bool FollowingReview::same_boundary(const ProtectedRoute& route) const {
    return limit_ && limit_->key == route.key && limit_->version == route.version &&
        route.reached <= limit_->boundary;
}

GateResult FollowingReview::approach(const Graph& graph, std::span<const TrafficOccupant> fleet,
    std::span<const ProtectedRoute> held, const ProtectedRoute& path, std::size_t count) {
    return checked_approach(graph, fleet, held, path, count);
}

FollowingReview::Tick FollowingReview::limit_wait(const ProtectedRoute& path, Tick until) {
    if (!same_boundary(path))
        limit_ = Limit{.key=path.key, .version=path.version, .boundary=path.reached, .until=until};
    else
        limit_->until = std::min(limit_->until, until);
    return limit_->until;
}

bool FollowingReview::expired(const ProtectedRoute& path, Tick now) const {
    return same_boundary(path) && now >= limit_->until;
}

std::optional<FollowingReview::Tick> FollowingReview::deadline(const ProtectedRoute& path) const {
    return same_boundary(path) ? std::optional{limit_->until} : std::nullopt;
}

std::optional<FollowingReview::Tick> FollowingReview::group_deadline(
    const Input& in, const ProtectedRoute& leader) const {
    const auto option = group_option(in, leader);
    return option ? std::optional{option->until} : std::nullopt;
}

std::optional<FollowingReview::Choice> FollowingReview::group_option(
    const Input& in, const ProtectedRoute& leader) const {
    if (!in.detour_available || !in.safe_here || in.chain.size() != 1 || !exit_confirmed(in.chain))
        return {};
    const auto& head = in.chain.front();
    const auto next = in.wanted.reached + head.free_edges + 1;
    Choice costs;
    if (head.key.empty() || head.key != leader.key || head.robot != leader.robot ||
        !head.has_exit || head.occupied != head.progress || head.target != head.occupied ||
        !direct_saves_time(in, costs) || !follows_at(in.wanted, next, leader) ||
        leader.nodes.size() != leader.edges.size() + 1 || leader.reached >= leader.edges.size() ||
        in.wanted.edges[next - 1] != leader.edges[leader.reached - 1]) return {};

    const auto end = wait_limit(in, costs);
    costs.until = same_boundary(in.wanted) ? std::min(end, limit_->until) : end;
    costs.peer = head.robot;
    costs.action = Action::Wait;
    return costs;
}

bool FollowingReview::same_crossing(const Input& in) const {
    if (!same_boundary(in.wanted) || limit_->boundary != in.wanted.reached ||
        !limit_->crossing || limit_->crossing != in.request.passage ||
        in.chain.size() != 1 || limit_->leader != in.chain.front().key) return false;
    const auto& head = in.chain.front();
    // Прежний проезд сохраняется при дописывании узлов после его выезда.
    // Одного изменения номера команды для этого недостаточно.
    const bool grew = in.request.released > limit_->released;
    if (head.extending) return head.revision == limit_->revision && grew;
    if (head.revision == limit_->revision) return in.request.released == limit_->released;
    return grew && head.revision > limit_->revision && head.revision - limit_->revision == 1;
}

bool FollowingReview::handover(const Input& in) const {
    if (!same_boundary(in.wanted) || in.chain.size() != 1) return false;
    const auto& head = in.chain.front();
    if (head.key.empty() || limit_->leader != head.key) return false;
    if (limit_->crossing) return false;
    if (head.state == State::Pending) return true;
    if (head.direction != Direction::Same) return false;
    if (head.state == State::WaitingBase) return true;
    if (head.state != State::Stopped || !head.has_exit) return false;

    // На последнем ребре driving может стать false раньше смены lastNodeId.
    // Ждём сверку только для той же команды и той же исходной точки.
    if (head.arriving && head.revision == limit_->revision && !limit_->moving_node.empty() &&
        head.occupied == limit_->moving_node && head.progress == head.occupied) return true;

    // Лидер принял следующую base на месте. Ждём начало движения в пределах
    // прежнего срока. Остановка в пути или пауза сюда не попадает.
    return !limit_->waiting_node.empty() && head.occupied == limit_->waiting_node &&
        head.revision > limit_->revision && head.revision - limit_->revision == 1;
}

void FollowingReview::remember_leader(const Input& in, bool following) {
    const auto& head = in.chain.front();
    auto& limit = *limit_;
    limit.leader = head.key;
    limit.crossing = in.request.passage;
    limit.released = in.request.released;
    // Между расчётами лидер может принять продление на ожидаемом узле.
    limit.waiting_node = head.state == State::WaitingBase ? head.occupied : head.recheck_at;
    limit.revision = head.revision;
    limit.moving_node = following && head.state == State::Moving ? head.occupied : std::string{};
    // Проезд следующего робота в цепочке не подтверждает движение ближайшего.
    if (head.state == State::Moving) limit.sync_until.reset();
}

// Потеря связи после начала сверки не означает, что ведущий выехал.
// Обычный Unknown у другого робота не создаёт такой остановки.
bool FollowingReview::missing_boundary_state(const Input& in) {
    const auto& path = in.wanted;
    if (!same_boundary(path) || !limit_->pending_exit) return false;
    const auto& pending = *limit_->pending_exit;
    const auto& head = in.chain.front();
    if (head.state != State::Unknown || head.key != pending.key || head.robot != pending.robot ||
        path.reached != limit_->boundary || path.reached + 1 >= path.edges.size() ||
        path.edges[path.reached + 1] != pending.edge) {
        limit_->pending_exit.reset();
        return false;
    }
    return !head.free_edges && path.reached && in.detour.nodes.size() > 1 &&
        in.detour.nodes[1] == path.nodes[path.reached - 1];
}

FollowingReview::Tick FollowingReview::sync_deadline(Tick now) {
    auto& sync = limit_->sync_until;
    if (!sync) sync = now + std::chrono::milliseconds(DetourTiming::max_state_review);
    return std::min(*sync, limit_->until);
}

FollowingReview::Choice FollowingReview::boundary_choice(const Input& in, Choice out) {
    if (!in.safe_here || !in.detour_available || in.chain.size() != 1 || !in.deadline) return out;
    const auto& head = in.chain.front();
    if (in.request.reason == RouteRequest::Reason::BoundarySync) {
        const auto next = in.wanted.reached + 1;
        if (!head.boundary_update || head.state != State::OutOfSync || next >= in.wanted.edges.size()) return out;
        limit_wait(in.wanted, wait_limit(in, out));
        limit_->pending_exit = PendingExit{head.robot, head.key, in.wanted.edges[next]};
        const auto until = sync_deadline(in.now);
        if (in.now < until) {
            out.until = until;
            out.action = Action::Sync;
        }
    }
    // Истечение срока не подтверждает выезд. Не запускаем новый таймер.
    if (out.action != Action::Sync) out.action = Action::Unconfirmed;
    out.peer = head.robot;
    return out;
}

FollowingReview::Choice FollowingReview::choose(const Input& in) {
    Choice out;
    if (in.chain.empty() || !direct_saves_time(in, out)) return out;
    if (in.request.reason == RouteRequest::Reason::BoundarySync || missing_boundary_state(in))
        return boundary_choice(in, std::move(out));
    const auto& last = in.chain.back();
    const bool following = exit_confirmed(in.chain);
    const bool crossing = in.request.reason == RouteRequest::Reason::Crossing;
    const bool release = in.request.reason == RouteRequest::Reason::Release;
    if ((in.request.passage || release) && (in.chain.size() != 1 || !in.detour_available ||
        !in.safe_here || (release && !in.deadline))) return out;
    const bool exiting = following || crossing;
    // Неподтверждённое продление не создаёт новое ожидание.
    const bool crossing_sync = in.request.reason == RouteRequest::Reason::CrossingSync;
    if (crossing_sync && !same_crossing(in)) return out;
    const bool syncing = crossing_sync || (last.state == State::OutOfSync && (last.adjacent_update || release));
    if (!exiting && !syncing && !handover(in)) {
        // Расхождение ещё не даёт права запустить таймер сверки.
        if (last.state == State::OutOfSync) out.action = Action::OutOfSync;
        return out;
    }
    const auto approach = following ? approach_edges(in) : 0;
    if (!approach && (!in.safe_here || !in.detour_available)) return out;

    // До расчёта окна можно предложить безопасный подъезд. Срок ещё не запускаем.
    if (!in.detour_available && !same_boundary(in.wanted)) {
        if (in.deadline && in.now >= *in.deadline) {
            out.action = Action::Expired;
            return out;
        }
        out.action = Action::Approach;
        out.edges = approach;
        out.peer = last.robot;
        return out;
    }

    return timed_choice(in, std::move(out), following, approach);
}

FollowingReview::Choice FollowingReview::timed_choice(const Input& in, Choice out,
                                                       bool following, std::size_t approach) {
    using namespace std::chrono;
    const auto& head = in.chain.front();
    const bool crossing = in.request.reason == RouteRequest::Reason::Crossing;
    const bool exiting = following || crossing;
    // Время до появления объезда не расходует этот срок. Новый State его не продлевает.
    const auto end = wait_limit(in, out);
    // У перекрёстка сравниваем оба полных маршрута. Первый срок не продлеваем
    // и не запускаем заново после очередного сообщения с тем же узлом.
    if (crossing) {
        // За выезжающим может уже получить base следующий робот. Сохраняем
        // запрос лишь до выхода прежнего владельца с того же перекрёстка.
        const bool same_exit = same_crossing(in) && limit_->waiting_node == head.recheck_at;
        if (!same_exit && (!in.request.clear_after_exit ||
            in.now + milliseconds(in.request.clearance_ms) >= end)) return out;
    }
    auto until = limit_wait(in.wanted, end);
    auto& limit = *limit_;
    if (!exiting) until = sync_deadline(in.now);
    if (in.now >= until) {
        // Повтор с тем же расхождением не открывает ещё одно окно.
        limit.until = until;
        out.action = Action::Expired;
        return out;
    }

    if (exiting) {
        remember_leader(in, following);
    } else if (head.state == State::WaitingBase) {
        // Запоминаем узел только после согласованного State и прогресса.
        limit.waiting_node = head.occupied;
        limit.revision = head.revision;
        limit.moving_node.clear();
    }
    if (approach) {
        out.edges = approach;
        limit.boundary = in.wanted.reached + out.edges;
    }
    out.action = approach ? Action::Approach : exiting ? Action::Wait : Action::Sync;
    out.peer = in.chain.back().robot;
    out.until = until;
    return out;
}
} // namespace traffic
