#include "missions/following/FollowingQueue.hpp"
#include "missions/ExtensionCommand.hpp"
#include "missions/MoveObservation.hpp"
#include "missions/RecoveryAssessment.hpp"
#include "fleet/Availability.hpp"
#include "traffic/PointPassage.hpp"
#include "traffic/RouteTail.hpp"
#include "traffic/TrafficSnapshot.hpp"

#include <algorithm>
#include <nlohmann/json.hpp>
#include <set>
#include <utility>

namespace traffic {
namespace {
using State = FollowingQueue::State;
using Direction = FollowingQueue::Direction;

bool continues(const ProtectedRoute& base, const ProtectedRoute& path) {
    return path.key == base.key && path.robot == base.robot && path.map == base.map &&
        path.version == base.version && path.reached == base.reached &&
        path.nodes.size() > base.nodes.size() && path.nodes.size() == path.edges.size() + 1 &&
        std::equal(base.nodes.begin(), base.nodes.end(), path.nodes.begin()) &&
        std::equal(base.edges.begin(), base.edges.end(), path.edges.begin());
}

// Прогресс без подтверждённого положения не снимает защиту габарита.
State step_state(const FollowingQueue& queue, const TrafficOccupant& owner,
                 const ProtectedRoute& base, const FollowingQueue::Peer& peer) {
    const auto& s = *peer.robot;
    if (!peer.step || !owner.has_mission || (!owner.pose && owner.radius.value_or(0) > 0))
        return State::OutOfSync;
    const auto& move = peer.step->move;
    if (!move.update_rejected().empty()) return State::Fault;
    if (peer.step->sending || move.revision() != move.confirmed_revision()) return State::Pending;
    if (!peer.step->matches(s, queue.instance, queue.now_ms) ||
        base.reached != move.last_node_index() || base.nodes.size() != move.released_nodes() ||
        queue.graph.find_node(owner.node) != base.nodes[base.reached])
        return State::OutOfSync;

    const bool end = base.reached == base.edges.size();
    if (move.waiting_for_release()) {
        if (!end || move.total_nodes() <= move.released_nodes() ||
            !stopped_on_node(s, queue.graph, owner.node)) return State::OutOfSync;
        if (!peer.plan || peer.plan->nodes.size() != move.total_nodes() ||
            !continues(base, *peer.plan)) return State::OutOfSync;
        return State::WaitingBase;
    }
    if (s.driving()) return end ? State::OutOfSync : State::Moving;
    return State::Stopped;
}

// Во время продления State и прогресс могут показать соседние ревизии.
// Возвращаем прежнюю ревизию только для того же движущегося робота.
std::optional<std::uint32_t> extension_from(const FollowingQueue& queue,
    const FollowingQueue::Peer& peer, const ProtectedRoute& base) {
    if (!peer.step || !peer.robot->driving() || base.reached >= base.edges.size()) return {};
    const auto& step = *peer.step;
    const auto& move = step.move;
    const auto& state = *peer.robot;
    const auto& order = state.observed_order();
    if (step.instance.empty() || step.instance != queue.instance || step.attempt != 1 ||
        step.robot != base.robot || step.mission.empty() || move.waiting_for_release() ||
        move.last_node_index() != base.reached || order.node_sequence() != 2ULL * base.reached ||
        state.last_node_id() != move.last_node_id() || move.released_nodes() <= base.reached + 1 ||
        move.total_nodes() < base.nodes.size() || !move.update_rejected().empty() ||
        !recovery_assessment::matches_order(state, std::string(step.mission), step.index, order.update_id()))
        return {};

    // До ответа dispatch проверяем саму команду. Замену маршрута не переносим.
    auto next = move.revision();
    if (step.sending) {
        const auto* cmd = peer.extension;
        if (!cmd || cmd->requires_scope() || cmd->state() == ExtensionCommand::State::Blocked) return {};
        const auto& req = cmd->request();
        if (req.has_replace_tail() || req.mission_id() != step.mission ||
            req.move_node_id() != "s" + std::to_string(step.index) ||
            req.released_nodes() != base.nodes.size()) return {};
        next = req.revision();
    }
    if (!next) return {};
    const auto previous = next - 1;
    const auto adjacent = [=](auto id) { return id == previous || id == next; };
    if (!adjacent(order.update_id()) || !adjacent(move.revision()) ||
        !adjacent(move.confirmed_revision()) || move.confirmed_revision() > move.revision()) return {};

    // Прогресс до продления описывает более короткую base, после — всю выданную.
    if (move.revision() == previous && move.released_nodes() >= base.nodes.size()) return {};
    if (move.revision() == next && move.released_nodes() != base.nodes.size()) return {};
    return previous;
}

State classify(const FollowingQueue& queue, const TrafficOccupant& owner,
               const ProtectedRoute* base, const FollowingQueue::Peer& peer,
               FollowingQueue::Link& link) {
    const auto* s = peer.robot;
    if (!s || s->robot_id() != owner.robot || s->connection() != fms::v1::CONNECTION_STATE_ONLINE ||
        !TrafficSnapshot::fresh_state_time(*s, queue.now_ms)) return State::Unknown;

    if (s->paused()) return State::Paused;
    if (s->safety().field_violation()) return State::FieldStop;
    if (!TrafficSnapshot::usable_at(s, queue.now_ms)) return State::Fault;

    // State, прогресс шага и занятая точка приходят разными сообщениями.
    if (!s->localized() || !s->has_pose() || s->pose().map_id() != queue.graph.map_id ||
        owner.map != queue.graph.map_id || owner.node != s->last_node_id() ||
        (owner.pose && (owner.pose->order != s->observed_order().order_id() ||
                        owner.pose->sequence != s->observed_order().node_sequence())))
        return State::OutOfSync;
    if (!base) {
        if (owner.stationary && !owner.has_mission && s->mission_id().empty() &&
            s->has_observed_order() && s->observed_order().idle() &&
            stopped_on_node(*s, queue.graph, owner.node)) return State::Idle;
        return State::Unknown;
    }
    const auto state = step_state(queue, owner, *base, peer);
    // Сверяем ревизии только после обычных проверок State и положения.
    if (owner.has_mission && owner.pose && !owner.stationary &&
        (state == State::Pending || state == State::OutOfSync)) {
        if (const auto previous = extension_from(queue, peer, *base)) {
            link.extending = true;
            link.revision = *previous;
        }
    }
    return state;
}

// Ребро входа определяет направление. Немедленный возврат по нему
// создаёт встречный конфликт, даже если оба приехали с одной стороны.
bool follows(const ProtectedRoute& path, std::size_t next, const ProtectedRoute& base,
             const ProtectedRoute& route) {
    if (!follows_at(path, next, base) || path.edges[next - 1] != base.edges[base.reached - 1])
        return false;
    return base.reached + 1 == route.nodes.size() || route.nodes[base.reached + 1] != path.nodes[next - 1];
}

// Габарит может закрыть и предыдущее ребро. До места расхождения
// проверяем непрерывную последовательность, включая направление.
bool shared_approach(const ProtectedRoute& path, std::size_t next,
                     const ProtectedRoute& base, std::size_t low) {
    for (auto i = next; i <= next + low && i < path.nodes.size(); ++i) {
        const auto start = low - (i - next);
        if (base.nodes[start] == path.nodes[next] && i < path.edges.size() &&
            std::equal(base.edges.begin() + start, base.edges.begin() + low + 1, path.edges.begin() + next))
            return true;
    }
    return base.nodes[low + 1] == path.nodes[next] && base.edges[low] == path.edges[next - 1];
}

// Ни один из двух индексов по отдельности не подтверждает освобождение.
void inspect_updates(const FollowingQueue& queue, const TrafficOccupant& owner,
                     const FollowingQueue::Peer& peer, const ProtectedRoute& base,
                     const ProtectedRoute& path, std::size_t next, FollowingQueue::Link& link) {
    if (!peer.step || !owner.pose || !owner.has_mission || base.map != path.map ||
        base.version != path.version || base.nodes.size() != base.edges.size() + 1) return;
    const auto& s = *peer.robot;
    const auto& move = peer.step->move;
    if (!s.localized() || s.pose().map_id() != path.map ||
        owner.map != path.map || owner.node != s.last_node_id() ||
        owner.pose->order != s.observed_order().order_id() ||
        owner.pose->sequence != s.observed_order().node_sequence() || owner.pose->sequence % 2 ||
        !peer.step->same_order(s, queue.instance, queue.now_ms) ||
        move.released_nodes() != base.nodes.size() || move.last_node_index() != base.reached) return;
    const std::size_t index = owner.pose->sequence / 2;
    const auto [low, high] = std::minmax(index, base.reached);
    if (high >= base.nodes.size() || high != low + 1 ||
        queue.graph.find_node(owner.node) != base.nodes[index] ||
        queue.graph.find_node(move.last_node_id()) != base.nodes[base.reached]) return;

    // У границы сообщения могут прийти в любом порядке. Поза уточняет
    // место остановки, но сама по себе не подтверждает освобождение.
    if (!s.driving() && high == base.edges.size() && move.total_nodes() > move.released_nodes() &&
        peer.step->attempt == 1 && !owner.stationary && move.waiting_for_release() == (base.reached == high) &&
        near_base_end(queue.graph, base, s)) {
        link.boundary_update = true;
        link.revision = move.confirmed_revision();
    }
    // Для обычной попутной сверки нужен ещё и общий подход.
    if (move.waiting_for_release() || (!s.driving() && (index != high || index != base.edges.size() ||
        !stopped_on_node(s, queue.graph, owner.node)))) return;
    link.adjacent_update = shared_approach(path, next, base, low);
}

// Итоговый State не является активным заказом. Проверяем его отдельно,
// чтобы обычная проверка движения по-прежнему отклоняла idle.
bool final_update(const FollowingQueue& queue, const TrafficOccupant& owner,
                  const FollowingQueue::Peer& peer, const ProtectedRoute& base) {
    if (!peer.step || !owner.stationary || !owner.pose || !owner.has_mission ||
        !peer.robot->observed_order().idle() || base.nodes.size() != base.edges.size() + 1 ||
        base.reached >= base.edges.size() || base.edges.size() - base.reached != 1 ||
        base.nodes.back() >= queue.graph.nodes.size()) return false;
    const auto& step = *peer.step;
    const auto& move = step.move;
    if (step.instance.empty() || step.instance != queue.instance || step.sending || step.attempt != 1 ||
        step.robot != base.robot || step.mission.empty() || move.waiting_for_release() ||
        move.revision() != move.confirmed_revision() || !move.update_rejected().empty() ||
        move.total_nodes() != base.nodes.size() || move.released_nodes() != move.total_nodes() ||
        move.last_node_index() != base.reached ||
        queue.graph.find_node(move.last_node_id()) != base.nodes[base.reached] ||
        owner.node != peer.robot->last_node_id() || owner.map != base.map ||
        owner.pose->order != peer.robot->observed_order().order_id() ||
        owner.pose->sequence != peer.robot->observed_order().node_sequence()) return false;

    const std::string mission{step.mission};
    return recovery_assessment::matches_idle_exit(*peer.robot, queue.graph, base,
        {.owner = base.key, .robot = base.robot, .order = {base.version, move.confirmed_revision()},
         .mission_id = mission, .order_id = mission + "-s" + std::to_string(step.index)});
}

std::string_view reason(State state) {
    switch (state) {
        case State::WaitingBase: return "waiting_base";
        case State::Moving:      return "moving";
        case State::Stopped:     return "stopped";
        case State::Paused:      return "paused";
        case State::FieldStop:   return "field_stop";
        case State::Fault:       return "fault";
        case State::Idle:        return "idle";
        case State::Pending:     return "pending";
        case State::OutOfSync:   return "out_of_sync";
        case State::Unknown:     return "unknown";
        case State::Cycle:       return "cycle";
    }
    return "unknown";
}
} // namespace

void to_json(nlohmann::json& out, const FollowingQueue::Link& link) {
    const auto direction = link.direction == Direction::Same ? "same" :
                           link.direction == Direction::Other ? "other" : "unknown";
    out = {{"robot", link.robot}, {"target", link.target}, {"state", reason(link.state)},
           {"direction", direction}, {"occupied", link.occupied}, {"progress", link.progress},
           {"recheck_at", link.recheck_at}, {"key", link.key}, {"free_edges", link.free_edges},
           {"adjacent_update", link.adjacent_update}, {"revision", link.revision}, {"has_exit", link.has_exit},
           {"arriving", link.arriving}};
    if (link.final_update) out["final_update"] = true;
    if (link.extending) out["extending"] = true;
    if (link.boundary_update) out["boundary_update"] = true;
}

std::vector<FollowingQueue::Link> FollowingQueue::inspect(const ProtectedRoute& wanted) const {
    std::vector<Link> chain;
    std::set<std::string> seen{wanted.robot};
    ProtectedRoute path = wanted;
    for (;;) {
        // Ищем владельца на исходном пути, пока выбор объезда не скрыл причину.
        // Для диагностики не предлагаем ни остановку, ни объезд.
        const auto gate = FixedRouteGate{}.plan_extension(
            graph, fleet, held, path, [](auto) { return false; });
        const auto next = gate.free_nodes;
        if (gate.blocking_robot.empty() || next <= path.reached || next >= path.nodes.size()) break;
        const auto owner = std::ranges::find(fleet, gate.blocking_robot, &TrafficOccupant::robot);
        if (owner == fleet.end()) break;

        auto& link = chain.emplace_back(Link{owner->robot, graph.nodes.at(path.nodes[next]).id,
                                             State::Unknown, Direction::Unknown, {}, owner->node, {}});
        link.free_edges = next - path.reached - 1;
        if (!seen.insert(owner->robot).second) {
            link.state = State::Cycle;
            break;
        }
        const auto it = std::ranges::find(held, owner->robot, &ProtectedRoute::robot);
        const auto* base = it == held.end() ? nullptr : &*it;
        auto peer = read(*owner, base);
        if (peer.step) link.progress = peer.step->move.last_node_id();
        link.state = classify(*this, *owner, base, peer, link);
        if (base) link.key = base->key;
        if (base && link.state == State::OutOfSync) {
            inspect_updates(*this, *owner, peer, *base, path, next, link);
            link.final_update = final_update(*this, *owner, peer, *base);
            if (link.final_update) link.revision = peer.step->move.confirmed_revision();
        }
        if (!base || (link.state != State::Moving && link.state != State::WaitingBase &&
                      link.state != State::Stopped)) break;

        link.revision = peer.step->move.confirmed_revision();
        link.has_exit = base->reached < base->edges.size();
        link.arriving = link.state == State::Stopped && at_last_edge_end(graph, *base, *peer.robot);
        const auto& route = link.state == State::WaitingBase ? *peer.plan : *base;
        const bool same = follows(path, next, *base, route);
        link.direction = same ? Direction::Same : Direction::Other;
        if (link.state == State::Moving) {
            // Следующая проверка по State. В расчёт входит только выданная base.
            const auto exit = DepartureGeometry{graph, fleet}.clear_after(
                base->robot, std::span(base->nodes).subspan(base->reached),
                path.robot, std::span(path.nodes).subspan(path.reached, next + 1 - path.reached));
            if (exit && *exit)
                link.recheck_at = graph.nodes.at(base->nodes.at(base->reached + *exit)).id;
            break;
        }
        if (!same || link.state != State::WaitingBase) break;
        path = std::move(*peer.plan);
    }
    return chain;
}

} // namespace traffic
