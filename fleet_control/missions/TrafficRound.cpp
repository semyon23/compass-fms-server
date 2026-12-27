#include "missions/TrafficRound.hpp"
#include "traffic/RouteEvaluation.hpp"

void MissionRunner::TrafficRound::index_candidates() {
    if (!candidates.empty()) return;
    for (const auto& c : ordered) candidates.emplace(c.mission->robot_id, &c);
}

traffic::TurnSearch MissionRunner::TrafficRound::start_search() {
    // У выданной очереди есть участники за пределами ближайшей встречной заявки.
    if (!branches.turns.empty() || !branches.orders.empty()) index_candidates();
    return traffic::TurnSearch(branches, runner.traffic_routes_, history.route_search,
        [this](const Turn& turn) { return passage_check.search_input(turn); });
}

void MissionRunner::TrafficRound::restore_approaches() {
    const auto read = [&](const std::string& id) -> std::optional<traffic::JointProgress> {
        const auto* mission = runner.missions_.find(id);
        const auto plan = runner.plans_.find(id);
        if (!mission || mission->state != "RUNNING" || !mission->current_step ||
            !runner.traffic_routes_.contains(mission->robot_id) ||
            plan == runner.plans_.end() || !snapshot.healthy(mission->robot_id)) return {};

        const auto& p = plan->second;
        const auto step = static_cast<std::size_t>(*mission->current_step);
        const auto* graph = runner.maps_.find(mission->map_id);
        if (!graph || p.traffic_version != graph->version || p.status_instance != runner.mission_stream_instance_ ||
            step >= p.step_attempts.size() || p.step_attempts[step] != 1 ||
            step >= p.progress.size() || !p.progress[step].update_rejected().empty()) return {};

        std::optional<std::uint32_t> pending_revision;
        if (const auto it = runner.extensions_.find(id); it != runner.extensions_.end()) {
            if (it->second.state() == ExtensionCommand::State::Blocked) return {};
            pending_revision = it->second.request().revision();
        }
        const auto& move = p.progress[step];
        return traffic::JointProgress{snapshot.base(mission->robot_id), move.revision(), move.confirmed_revision(),
            pending_revision, runner.at_tail_boundary(*mission, p, step, *graph)};
    };
    history.restore_approaches(previous, {runner.mission_stream_epoch_, runner.joint_cycle_, read,
        [&](const std::string& id) { runner.passage_order_.postpone(id, traffic::PassageOrder::Wait::Approach); }});
}

void MissionRunner::TrafficRound::resume() {
    pending.reserve(ordered.size());
    bids.reserve(ordered.size());
    if (!search.empty()) {
        for (const auto& [edge, p] : opposing) {
            const auto& [map, from, to] = edge;
            const bool future = p.mission->current_step != static_cast<int>(p.step);
            entries.emplace(std::pair{map, to}, future ? std::string_view{} : p.mission->robot_id);
        }
    }
    runner.passage_order_.resume(follow_turn, [&] { return reservations.full(); });
}

auto MissionRunner::TrafficRound::preview(const Graph& graph) -> const Previews& {
    auto [it, fresh] = previews.try_emplace(graph.map_id);
    if (!fresh) return it->second;
    for (const auto& c : ordered) {
        const auto& m = *c.mission;
        const auto& p = *c.plan;
        if (m.map_id != graph.map_id || p.traffic_version != graph.version ||
            p.status_instance != runner.mission_stream_instance_ || runner.extensions_.contains(m.id) ||
            history.confirmations.contains(m.id) || m.transit_yield || !m.yield_from.empty() ||
            !snapshot.healthy(m.robot_id)) continue;
        const auto& base = runner.traffic_routes_.at(m.robot_id);
        const auto& state = p.progress[c.step];
        if (base.nodes.size() != state.released_nodes() || base.reached != state.last_node_index()) continue;
        std::span<const std::string> next;
        if (c.step + 1 < p.routes.size() && m.steps[c.step].actions.empty())
            next = p.routes[c.step + 1];
        if (auto peer = Routes::preview(graph, base, p.routes[c.step], next))
            it->second.push_back(std::move(*peer));
    }
    return it->second;
}

bool MissionRunner::TrafficRound::with_scene(const Graph& graph, const traffic::GrantWindow& window,
        const std::string& robot, const TurnPass::Evaluate& evaluate) {
    index_candidates();
    if (!passages) passages.emplace(runner.traffic_passages(active));
    const auto can_stop = [&](const auto& plan, auto at, std::string_view replaced) {
        const auto& p = *candidates.at(plan.robot);
        const auto node = plan.nodes[at];
        const bool final = at == plan.edges.size();
        return (final || passages->can_wait(graph.map_id, graph.nodes[node].id, plan.robot, replaced)) &&
            runner.stop_admitted(*p.mission, *p.plan, p.step, node, final, false);
    };
    bool visited = false;
    const auto check = [&](auto& router, auto fleet, auto exits) {
        visited = true;
        return evaluate(traffic::RouteScene{graph, router, window, fleet, runner.traffic_routes_, exits, can_stop});
    };
    if (!runner.with_joint_exits(graph, robot, check)) return false;
    // Без защищённых выездов with_joint_exits не вызывает check.
    if (visited) return true;
    auto* router = runner.maps_.router(graph.map_id);
    return router && check(*router, std::span(snapshot.occupants()), std::span<const traffic::RequiredDeparture>{});
}

void MissionRunner::TrafficRound::link() {
    for (const auto& occupant : snapshot.occupants()) inventory.emplace(occupant.robot, &occupant);
    linked_at = reservations.count();
    std::map<std::string, std::vector<traffic::LinkedReady>> ready_by_map;
    for (const auto& c : ordered) {
        const auto& m = *c.mission;
        const auto* graph = runner.maps_.find(m.map_id);
        if (!graph || c.step_attempt != 1 || runner.extensions_.contains(m.id) ||
            history.confirmations.contains(m.id) || runner.passage_order_.postponed(m.id) ||
            !snapshot.healthy(m.robot_id) ||
            !branches.allows(m, c.step, runner.traffic_routes_.at(m.robot_id), c.plan->service_turn) ||
            !runner.confirmed_boundary(m, *c.plan, c.step, *graph)) continue;
        ready_by_map[m.map_id].push_back({m.robot_id, m.priority, c.rank.score});
    }
    for (const auto& [map, ready] : ready_by_map)
        if (ready.size() >= 2) link_map(map, ready);

    for (const auto& [id, prior] : linked)
        if (prior.moves()) earlier_by_map[prior.limit.map].push_back(prior.limit);
}

void MissionRunner::TrafficRound::link_map(const std::string& map,
                                          const std::vector<traffic::LinkedReady>& ready) {
    const auto& graph = *runner.maps_.find(map);
    const auto* planner = runner.maps_.timed_detour(map);
    if (!planner) return;
    // Пустой идентификатор сохраняет защиту выездов обоих участников.
    with_scene(graph, planner->grant_window, {}, [&](const auto& scene) {
        return runner.with_passage_routes(graph, opposing, candidates, [&](auto routes) {
            linked.merge(traffic::linked_turns(scene, routes, ready));
            return true;
        });
    });
}

auto MissionRunner::TrafficRound::select_pair(const GrantCandidate& c, const Graph& graph,
        const traffic::ProtectedRoute& path, const traffic::GateResult& gate,
        const traffic::DetourTiming& timing) -> std::optional<Turn> {
    // Смена резерва разрешает новый расчёт только до прежнего срока.
    auto limit = Turn::Clock::time_point::max();
    const auto available = [&](const GrantCandidate& p, const auto& route) {
        const auto& job = *p.mission;
        if (job.transit_yield || !job.yield_from.empty() || p.step_attempt != 1 ||
            runner.passage_order_.postponed(job.id) || history.confirmations.contains(job.id) ||
            branches.in_group(route)) return false;
        const auto prior = runner.passage_order_.pair_limit(job.id, route, p.plan->detour_review);
        if (!prior) return false;
        limit = std::min(limit, *prior);
        return timing.tick < limit;
    };
    if (!available(c, path)) return {};
    std::vector<traffic::ReadyPassage> peers;
    runner.has_ready_opposing(graph, *c.mission, opposing,
        std::span(path.nodes).subspan(path.reached), now, &peers);
    if (peers.size() != 1) return {}; // Группу из трёх оставляем общему планировщику.
    const auto& peer = peers.front();
    index_candidates();
    const auto it = candidates.find(peer.path.robot);
    if (it == candidates.end() || !available(*it->second, peer.path)) return {};
    const auto wait = runner.detour_waits_.find(it->second->mission->id);
    std::optional<Turn> turn;
    if (!with_scene(graph, timing.planner.grant_window, path.robot, [&](const auto& scene) {
        turn = traffic::opposing_turn(scene, {path, c.rank,
            c.plan->grant_wait.credit(c.mission->priority)}, peer, gate, timing,
            wait == runner.detour_waits_.end() ? nullptr : &wait->second);
        return turn.has_value();
    })) return {};
    turn->until = std::min(turn->until, limit);
    return turn;
}

void MissionRunner::TrafficRound::rank() {
    // Очередность не даёт разрешения. PassageQueue проверяет каждый въезд повторно.
    const PassageRanking ranking{runner, snapshot, reservations, active, passages, linked, linked_at,
                                 reservations.count(), pending, bids};
    PassageQueue{turn_pass, ranking, tick}.run(following);
}

void MissionRunner::TrafficRound::resolve() {
    runner.resolve_waits(turn_pass, blocked, tick);
}
