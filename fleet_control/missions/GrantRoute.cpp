#include "missions/GrantRoute.hpp"
#include "missions/GrantWindowCheck.hpp"
#include "traffic/RouteReview.hpp"

using nlohmann::json;

void MissionRunner::GrantRoute::run() {
    if (!choose_route() || stop_for_review()) return;

    check_previous_approach();
    if (recheck_exit_approach()) return;
    check_service_turn();
    review_queue();
    review_following(0, detour_group);
    if (request_yield() || try_side_exit() || try_junction()) return;
    record_reason();
    if (movement.action == Action::Wait) {
        enqueue_follower();
        record_wait();
        return;
    }

    GrantWindowCheck window{*this};
    window.run();
}

bool MissionRunner::GrantRoute::choose_route() {
    const Planner::Evaluate review = [this](Tail mode, const routing::Route* detour) {
        return evaluate(mode, detour);
    };
    const auto check = continuation.prepare(review);
    if (check == Planner::Check::Recheck) {
        job.plan.base_wait.note("recheck");
        return false;
    }
    if (check == Planner::Check::Compare) recheck_clear_tail = false;
    else configure_branches();

    grants_when_checked = pass.reservations.count();
    check_with_history();
    // Сначала проверяем физический проход. На остановке сравниваем
    // найденный объезд с остальными путями до формирования заявки.
    detour_group = runner.choose_group(first_grant, &allowed);
    if (!continuation.review(allowed, detour_group.has_value(), review)) {
        job.plan.base_wait.note("recheck");
        return false;
    }
    if (continuation.applied()) {
        detour_group = runner.choose_group(first_grant, &allowed);
        if (detour_group) {
            continuation.keep_group_route(allowed);
            detour_group.reset();
        }
    }
    validate_shorter_tail();
    return true;
}

traffic::RouteContinuation MissionRunner::GrantRoute::evaluate(Tail mode, const routing::Route* detour) {
    checked = pass.turn_pass.revision_of(job.candidate);
    if (!checked) return {};
    traffic::RouteContinuation choice;
    constexpr auto budget = traffic::DetourTiming::max_exit_wait;
    const auto left = budget - std::min<std::uint64_t>(budget, job.candidate.rank.wait_ms);
    std::span<const traffic::ProtectedRoute> earlier;
    if (mode == Tail::Confirmed && pass.reservations.count() == pass.linked_at && !pass.linked.empty())
        earlier = pass.earlier_by_map[job.mission->map_id];
    const auto evaluate = [&](const auto& scene, const auto& path,
                              std::span<const traffic::PassageRoute> routes = {}) {
        choice = job.plan.route_review.evaluate(scene, {path, mode, job.remaining,
            static_cast<traffic::Time>(left), timing.observe,
            [&](const auto& p, auto i) { return job.same_direction(p.nodes, i); },
            routes, earlier, detour}, job.decision_tick);
        return true;
    };
    const bool ready = pass.with_scene(*job.graph, job.timed->grant_window, job.mission->robot_id, [&](const auto& scene) {
        if (mode != Tail::Confirmed) return evaluate(scene, job.wanted);
        return runner.with_passage_routes(*job.graph, pass.opposing, pass.candidates, [&](auto routes) {
            // Берём тот же план с признаком конечной стоянки, что и для очереди.
            for (const auto& r : routes)
                if (r.base.robot == job.mission->robot_id) return evaluate(scene, r.plan, routes);
            return false;
        });
    });
    if (!ready) return {};
    return choice;
}

void MissionRunner::GrantRoute::configure_branches() {
    if (!job.stage_first_base && job.plan.traffic_detours[job.step] && !job.mission->transit_yield &&
        job.candidate.step_attempt == 1 && can_replan_actions(job.actions)) {
        if (auto* router = runner.maps_.router(job.mission->map_id)) {
            timing.fork.emplace(*router, [this](std::uint32_t node, bool final) {
                const bool ok = runner.stop_admitted(*job.mission, job.plan, job.step, node, final, false);
                pass.capture.observe([&](json& f) { f["fork_stops"][std::to_string(node)] = ok; });
                return ok;
            }, [this](auto from, auto p, auto x) {
                // Проверка остановки уже построила снимок заявок этого цикла.
                const bool ok = pass.passages && pass.passages->followers_to_fork(job.mission->map_id,
                    job.mission->robot_id, job.graph->nodes[from].id, job.graph->nodes[p].id, job.graph->nodes[x].id);
                pass.capture.observe([&](json& f) { f["fork_followers"] = ok; });
                return ok;
            });
        }
    }
    // Сравниваем ветки только перед ближайшей развилкой.
    if (job.at_boundary && !job.plan.detour_review && job.old_size < job.wanted.nodes.size() &&
        job.timed->grant_window.is_junction(job.wanted.nodes[job.old_size]) &&
        pass.branches.allows(*job.mission, job.step, job.wanted, job.plan.service_turn)) {
        timing.branch.emplace(job.candidate.rank.wait_ms, [this](std::uint32_t node) {
            const bool ok = runner.stop_admitted(*job.mission, job.plan, job.step, node, false, false);
            pass.capture.observe([&](json& f) { f["branch_stops"][std::to_string(node)] = ok; });
            return ok;
        });
        pass.capture.observe([](json& f) { f["compare_branches"] = true; });
    }
}

traffic::GateResult MissionRunner::GrantRoute::check_route() const {
    return runner.traffic_gate_.plan_extension(
        *job.graph, pass.snapshot.occupants(), pass.reservations.held(), job.wanted, job.can_wait, detour_router,
        &timing, job.wait_for_step_confirmation, &job.timed->grant_window, job.stage_first_base,
        [&](auto i) { return job.same_direction(job.wanted.nodes, i); },
        recheck_clear_tail, job.allow_following_approach, recheck_cyclic_approach);
}

void MissionRunner::GrantRoute::check_with_history() {
    // После новой выдачи в этом проходе исходный снимок уже устарел.
    const bool stable_boundary = pass.reservations.count() == 0 && job.at_boundary && job.progress.waiting_for_release() &&
        !job.stage_first_base && !timing.transit_clearance && !job.mission->transit_yield &&
        job.mission->yield_from.empty() && !job.plan.detour_review;
    const auto evidence = [&](const traffic::ProtectedRoute& lead)
            -> std::optional<traffic::WaitContinuity::Evidence> {
        const auto self = pass.snapshot.state_time(job.mission->robot_id);
        const auto peer = pass.snapshot.state_time(lead.robot);
        if (!self || !peer) return {};
        const auto motion = timing.observe(lead);
        if (!motion.moving_order || !motion.confirmed_exit_edges) return {};
        const traffic::WaitContinuity::Evidence sample{
            *self, *peer, job.progress.revision(), job.candidate.step_attempt, *motion.moving_order,
            motion.confirmed_exit_edges, job.progress.base_requested(), job.candidate.rank.score};
        pass.capture.observe([&](json& f) {
            f["wait_states"] = {sample.self_state_ms, sample.leader_state_ms};
        });
        return sample;
    };
    const auto kept = stable_boundary ? pass.history.continuity.repeat(job.wanted, timing, evidence) : std::nullopt;
    // Не используем value_or(check_route()) — он выполнит поиск даже при совпадении.
    allowed = kept ? *kept : check_route();
    // Отказ из-за дальнего резерва не даёт места в очереди.
    if (job.at_boundary && job.progress.waiting_for_release() && !allowed.granted &&
        !allowed.blocking_robot.empty()) {
        const auto it = runner.traffic_routes_.find(allowed.blocking_robot);
        if (it != runner.traffic_routes_.end() && pass.snapshot.healthy(it->first))
            job.plan.grant_wait.observe_blocker(job.wanted, it->second);
    }
    if (kept) pass.capture.observe([](json& f) { f["wait_reused"] = true; });
    else if (stable_boundary && allowed.wait)
        pass.history.continuity.remember(job.wanted, allowed, pass.reservations.held(), pass.snapshot.occupants(), evidence);
}

void MissionRunner::GrantRoute::validate_shorter_tail() {
    if (allowed.shorter_tail && !job.stage_first_base &&
        (!detour_group || (!detour_group->first && !detour_group->peer))) {
        // Свободный короткий путь должен дать допустимый участок
        // движения. Иначе на этом же снимке проверяем прежний хвост.
        const auto& route = *allowed.detour;
        const auto& window = job.timed->grant_window;
        const auto clear = allowed.released_nodes - job.old_size;
        const auto opposing_edge = [&](std::size_t i) {
            return runner.opposing_lane(pass.opposing, job.graph->map_id, job.graph->nodes[route.nodes[i]].id,
                                 job.graph->nodes[route.nodes[i + 1]].id, job.mission->robot_id).shared;
        };
        const auto admitted = [&](std::size_t i) {
            return (!detour_group || i <= detour_group->edge_limit) &&
                runner.stop_admitted(*job.mission, job.plan, job.step, route.nodes[i], i + 1 == route.nodes.size(), false);
        };
        if (!traffic::usable_turn(window, job.current, route, clear, job.remaining, job.can_wait, opposing_edge, admitted)) {
            continuation.discard_turn();
            // Если выход с новой ветки закрыт очередью или стоянкой,
            // перепроверяем исходный подъезд без повторного выбора той же ветки.
            if (allowed.free_nodes || continuation.choice().passage) detour_router = nullptr;
            recheck_clear_tail = false;
            recheck_cyclic_approach = false;
            timing.fork.reset();
            timing.branch.reset();
            pass.capture.observe([](json& f) { f.erase("compare_branches"); });
            allowed = check_route();
            detour_group = runner.choose_group(first_grant, &allowed);
        }
    }
}

void MissionRunner::GrantRoute::check_entry() {
    const auto unreleased = std::span(job.plan.routes[job.step]).subspan(job.old_size - 1);
    if (!allowed.granted && !allowed.detour && !allowed.wait &&
        !job.wait_for_step_confirmation && job.progress.waiting_for_release() &&
        runner.at_opposing_entry(pass.opposing, *job.mission, unreleased) &&
        runner.ready_to_cross(*job.mission, job.plan, job.step, *job.graph, job.current)) {
        // Дальний блокер может скрыть доступный выезд за общей полосой.
        // При ближайшем выходе проверяем только выбранный префикс.
        const auto group = runner.choose_group(first_grant);
        if (group && group->first && (group->shared.any() || allowed.first_approach)) {
            auto route = job.wanted;
            if (group->shared.any()) {
                route.nodes.resize(job.old_size + group->edge_limit);
                route.edges.resize(route.nodes.size() - 1);
            }
            const auto physical = runner.traffic_gate_.check(*job.graph, pass.snapshot.occupants(), pass.reservations.held(), route);
            if (physical.granted) {
                entry_group = group;
                allowed = physical;
            }
        }
    }
}

bool MissionRunner::GrantRoute::stop_for_review() {
    const auto stop = continuation.stop(job.plan.route_review.deadline());
    if (checked) pass.capture.continuation(continuation.choice(), continuation.original(),
                                      continuation.applied(), job.decision_tick);
    if (!stop) check_entry();
    pass.capture.gate(allowed, timing, entry_group, job.stage_first_base, job.recheck_departure,
                 recheck_clear_tail, recheck_cyclic_approach, detour_router, job.wait_for_step_confirmation);
    if (stop) {
        if (stop->action == Action::Recheck) job.plan.base_wait.note("recheck");
        else job.plan.base_wait.note("review", stop->peer);
        if (stop->until) runner.traffic_wakeup_.watch(stop->peer, *stop->until);
        pass.capture.finish(*job.graph, std::span(job.wanted.nodes).subspan(job.old_size - 1), pass.opposing, job.mission->robot_id);
        return true;
    }
    return false;
}
