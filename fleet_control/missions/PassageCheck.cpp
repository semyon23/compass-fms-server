#include "missions/PassageCheck.hpp"

#include <algorithm>

std::optional<traffic::TurnRoutes::Approach> MissionRunner::PassageCheck::approach(
    const traffic::ProtectedRoute& base, const Graph& graph, const traffic::TimedDetourPlanner& timed) const {
    const auto it = candidates.find(base.robot);
    if (it == candidates.end() || !snapshot.healthy(base.robot)) return {};
    const auto& c = *it->second;
    const auto& m = *c.mission;
    if (m.map_id != base.map || m.transit_yield || c.step_attempt != 1 ||
        confirmations.contains(m.id) || c.plan->traffic_version != graph.version ||
        c.plan->progress[c.step].released_nodes() != base.nodes.size()) return {};

    traffic::Time eta = 0;
    if (base.reached == base.edges.size()) {
        if (!runner.confirmed_boundary(m, *c.plan, c.step, graph)) return {};
    } else {
        // Время до границы нужно только для сравнения маршрутов.
        constexpr auto age = traffic::DetourTiming::state_interval;
        const auto motion = runner.detour_observation(graph, base, timed.forecast, now_ms, age).progress;
        if (!motion) return {};
        const auto left = std::span(base.edges).subspan(base.reached);
        const auto arrival = timed.grant_window.confirmed_approach_time(left, *motion, age);
        if (!arrival) return {};
        eta = *arrival;
    }
    return traffic::TurnRoutes::Approach{requested_path(graph, c, base), eta};
}

std::optional<traffic::TurnSearch::Input> MissionRunner::PassageCheck::search_input(
    const traffic::GroupTurn& turn) const {
    const auto& map = turn.route.map;
    const auto* graph = runner.maps_.find(map);
    const auto* timed = runner.maps_.timed_detour(map);
    auto* router = runner.maps_.router(map);
    if (!graph || !timed || !router || turn.route.version != graph->version) return {};
    auto group = traffic::TurnRoutes::collect(turn, runner.traffic_routes_,
        [&](const auto& base) { return approach(base, *graph, *timed); });
    if (!group) return {};
    return traffic::TurnSearch::Input{*graph, *router, std::move(*group)};
}

bool MissionRunner::PassageCheck::available(const Mission& job) const {
    return !runner.passage_order_.postponed(job.id) && !runner.extensions_.contains(job.id) &&
           !confirmations.contains(job.id) && snapshot.healthy(job.robot_id);
}

bool MissionRunner::PassageCheck::valid_path(
    const GrantCandidate& entry, const traffic::ProtectedRoute& path,
    const Graph& graph, const traffic::TrafficPassages& passages) const {
    const auto& job = *entry.mission;
    const auto& base = reservations.base(job.robot_id);
    if (base.key != path.key || base.robot != path.robot || base.reached != path.reached ||
        base.edges.size() != path.reached || entry.plan->traffic_version != path.version) return false;

    // Сверяем только участок до выезда. Изменение пути за ним допустимо.
    const auto& nodes = entry.plan->routes[entry.step];
    const auto& edges = entry.plan->edges[entry.step];
    if (nodes.size() < path.nodes.size() || edges.size() < path.edges.size()) return false;
    for (auto i = path.reached; i < path.edges.size(); ++i)
        if (graph.edges.at(path.edges[i]).id != edges[i] ||
            graph.nodes.at(path.nodes[i + 1]).id != nodes[i + 1]) return false;
    const auto stop = path.nodes.back();
    return passages.can_wait(job.map_id, graph.nodes[stop].id, job.robot_id) &&
           runner.stop_admitted(job, *entry.plan, entry.step, stop,
                                reaches_step_end(*entry.plan, entry.step, path), false);
}

std::optional<MissionRunner::PassageCheck::Members> MissionRunner::PassageCheck::validate(
    const GrantCandidate& owner, const traffic::GroupTurn& turn, const Graph& graph,
    const traffic::TrafficPassages& passages) const {
    const auto& job = *owner.mission;
    if (!available(job) || !snapshot.healthy(turn.leader) ||
        !runner.at_tail_boundary(job, *owner.plan, owner.step, graph) ||
        !valid_path(owner, turn.route, graph, passages)) return {};

    // При смене задания у того же робота ключ шага уже другой.
    Members members{&owner, {}};
    for (const auto& key : turn.yielding) {
        const auto peer = std::ranges::find_if(ordered, [&](const auto& p) {
            return reservations.base(p.mission->robot_id).key == key;
        });
        if (peer == ordered.end() || !available(*peer->mission) ||
            !runner.confirmed_boundary(*peer->mission, *peer->plan, peer->step, graph)) return {};
        if (turn.peer && key == turn.peer->key) members.first = &*peer;
        members.waiting.push_back(&*peer);
    }
    const auto* first = members.first;
    if (turn.peer && (first == &owner || first->mission->transit_yield ||
                      !valid_path(*first, *turn.peer, graph, passages))) return {};
    if (!same_group(owner, turn, members, graph, passages)) return {};
    members.waiting.push_back(&owner);
    return members;
}

bool MissionRunner::PassageCheck::same_group(
    const GrantCandidate& owner, const traffic::GroupTurn& turn, const Members& members,
    const Graph& graph, const traffic::TrafficPassages& passages) const {
    const auto& job = *owner.mission;
    const auto& base = reservations.base(job.robot_id);
    std::vector<traffic::ReadyPassage> ready;
    const auto collect = [&](const Mission& m, const traffic::ProtectedRoute& path) {
        runner.has_ready_opposing(graph, m, opposing, std::span(path.nodes).subspan(path.reached), now_ms, &ready);
    };
    collect(job, turn.route);
    if (turn.pair) {
        // Для пары важны обе полные цели. Они влияют на стоимость объезда.
        if (members.waiting.size() != 1 || !turn.pair->matches(requested_path(graph, owner, base), ready))
            return false;
        collect(*members.waiting.front()->mission, turn.pair->b);
    } else if (turn.peer) {
        collect(*members.first->mission, *turn.peer);
    }

    // Новый встречный у любого въезда требует пересчёта всей группы.
    if (std::ranges::any_of(ready, [&](const auto& p) {
        return p.path.key != base.key && !std::ranges::contains(turn.participants, p.path.key);
    })) return false;
    if (!turn.order) return true;
    const auto stop = base.nodes.back();
    return owner.step_attempt == 1 && passages.can_wait(job.map_id, graph.nodes[stop].id, job.robot_id) &&
           runner.stop_admitted(job, *owner.plan, owner.step, stop, false, false) &&
           turn.order->precedes(requested_path(graph, owner, base), ready) &&
           ready.size() == turn.participants.size() &&
           std::ranges::all_of(members.waiting, [](const auto* p) { return p->step_attempt == 1; }) &&
           std::ranges::none_of(ready, [&](const auto& p) { return p.rank.score > owner.rank.score; });
}
