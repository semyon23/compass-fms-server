#include "missions/GrantRoute.hpp"
#include "missions/FollowingRelease.hpp"

namespace {
using Review = traffic::FollowingReview;
using Action = Review::Action;

std::string_view decision_name(Action action) {
    switch (action) {
        case Action::Wait:     return "wait";
        case Action::Sync:     return "sync";
        case Action::Approach: return "approach";
        case Action::Detour:   return "detour";
    }
    return "detour";
}
} // namespace

bool MissionRunner::GrantRoute::can_review_following() const {
    // На первом узле тоже нужен подтверждённый State с границей текущего заказа.
    if (!job.at_boundary || job.candidate.step_attempt != 1 ||
        !job.progress.waiting_for_release() || job.current.reached + 1 != job.old_size ||
        !allowed.granted || !allowed.detour || allowed.shorter_tail || allowed.first_approach ||
        allowed.review_at_fork || allowed.wait || job.turn ||
        timing.transit_clearance || pass.previous.contains(job.mission->id)) return false;

    if (timing.waiting && (timing.waiting->parallel_exit || timing.waiting->queue)) return false;
    return !runner.passage_order_.held(job.mission->id) &&
        pass.branches.allows(*job.mission, job.step, job.wanted, job.plan.service_turn);
}

bool MissionRunner::GrantRoute::following_stop(std::size_t offset) const {
    const auto at = job.current.reached;
    const auto node = job.wanted.nodes[at + offset];
    if (job.timed->grant_window.is_junction(node)) return false;
    if (offset && runner.opposing_lane(pass.opposing, job.graph->map_id,
        job.graph->nodes[job.wanted.nodes[at]].id, job.graph->nodes[node].id, job.mission->robot_id).shared)
        return false;
    return job.can_wait(node) && runner.stop_admitted(*job.mission, job.plan, job.step, node, false, false);
}

std::optional<traffic::GrantTime> MissionRunner::GrantRoute::following_deadline() const {
    auto until = job.plan.route_review.deadline_for(job.current);
    const auto cap = [&](traffic::GrantTime end) {
        if (!until || end < *until) until = end;
    };
    if (const auto end = job.plan.following_review.deadline(job.current)) cap(*end);
    if (const auto it = pass.branches.turns.find(job.mission->id); it != pass.branches.turns.end() &&
        it->second.route.key == job.current.key && it->second.route.reached == job.current.reached)
        cap(it->second.until);
    if (const auto* wait = timing.waiting; wait && wait->route_key == job.current.key) {
        cap(wait->until);
        if (wait->continuation_deadline) cap(*wait->continuation_deadline);
        if (wait->review) cap(wait->review->until);
    }
    if (const auto& r = job.plan.detour_review; r && r->route == job.current.key &&
        r->reached == job.current.reached) cap(r->until);
    return until;
}

std::optional<traffic::GrantTime> MissionRunner::GrantRoute::following_group(
    const traffic::ProtectedRoute& leader) const {
    if (!can_review_following()) return {};
    const auto& chain = job.following();
    if (chain.empty() || chain.front().key != leader.key) return {};
    return job.plan.following_review.group_deadline({*job.graph, job.timed->grant_window, job.wanted,
        *allowed.detour, chain, job.decision_tick, following_deadline(), following_stop(0), false}, leader);
}

traffic::GateResult MissionRunner::GrantRoute::following_prefix(const traffic::FollowingQueue::Link& leader) {
    const auto& path = job.wanted;
    const auto& graph = *job.graph;
    const traffic::FollowingRelease release{graph, job.timed->grant_window,
        pass.snapshot.occupants(), pass.reservations.held(), path, leader};
    const auto prefix = release.propose(
        [&](auto i) { return job.same_direction(path.nodes, i); },
        [&](auto i) {
            return runner.opposing_lane(pass.opposing, graph.map_id,
                graph.nodes[path.nodes[i]].id, graph.nodes[path.nodes[i + 1]].id, path.robot).shared;
        });
    if (prefix.granted) {
        checked = pass.turn_pass.revision_of(job.candidate);
        if (!checked) return {};
        following_edges = prefix.released_nodes - job.old_size;
        return prefix;
    }

    // До освобождения пути допустимо только общее ребро до развилки.
    if (allowed.detour && leader.free_edges && !allowed.detour->edges.empty() &&
        path.edges[path.reached] == allowed.detour->edges.front() && following_stop(1))
        return Review::approach(graph, release.fleet, release.held, path);
    return {};
}

std::size_t MissionRunner::GrantRoute::following_on_wait() {
    // Если планировщик уже сравнил пути, его отказ остаётся в силе.
    if (checked) return continuation.following_edges(allowed);
    if (allowed.granted || allowed.wait || allowed.detour || job.turn || allowed.blocking_robot.empty())
        return 0;
    const auto& chain = job.following();
    if (chain.empty() || chain.front().robot != allowed.blocking_robot) return 0;

    // Без объезда сохраняем прежний предел подъезда. Границу внутри
    // перекрёстка и продвижение по неподтверждённому State отклоняем.
    const auto limit = traffic::FixedRouteGate::following_approach(allowed, job.wanted, job.current,
        pass.reservations.held(), job.timed->grant_window,
        [&](auto i) { return job.same_direction(job.wanted.nodes, i); });
    if (!limit || !following_prefix(chain.front()).granted) return 0;
    return following_edges <= limit ? following_edges : 0;
}

bool MissionRunner::GrantRoute::review_following(std::size_t detour_edges) {
    if (!can_review_following()) return false;
    // Участников общей очереди проверяет wait_for_group на том же снимке.
    if (detour_group && (detour_group->first || detour_group->peer || detour_group->joint ||
        detour_group->order || detour_group->merge || !detour_group->lead_robot.empty() ||
        detour_group->retained_order || detour_group->shared.any())) return false;
    const auto& chain = job.following();
    const auto direct = std::span(job.wanted.nodes).subspan(job.current.reached);
    if (chain.empty() || direct.size() < 2 || timing.ready_opposing(direct)) return false;

    // Сверка двух сообщений может только отложить уже выбранный объезд.
    if (continuation.applied() && !traffic::FollowingRelease::can_sync(
        continuation.choice(), *allowed.detour, chain.front())) return false;
    // Замена пути после выбора границы сделала бы недействительными ссылки на объезд.
    const bool available = detour_edges != 0;
    auto prefix = available || continuation.applied() ? traffic::GateResult{} : following_prefix(chain.front());
    if (!available && !prefix.granted) return false;
    const auto choice = job.plan.following_review.choose({*job.graph, job.timed->grant_window, job.wanted,
        *allowed.detour, chain, job.decision_tick, following_deadline(), available && following_stop(0),
        prefix.granted, following_edges, available});
    if (choice.action != Review::Action::Approach) following_edges = 0;
    pass.capture.observe([&](nlohmann::json& f) {
        const auto left = choice.until > job.decision_tick ?
            std::chrono::ceil<std::chrono::milliseconds>(choice.until - job.decision_tick).count() : 0;
        f["following_choice"] = {{"action", decision_name(choice.action)}, {"peer", choice.peer},
            {"advance_edges", following_edges}, {"detour_edges", detour_edges},
            {"direct_ms", choice.direct_ms}, {"detour_ms", choice.detour_ms}, {"left_ms", left}};
    });
    if (choice.action == Review::Action::Detour) return false;
    if (choice.action == Review::Action::Approach) {
        // Обычная проверка окна, очереди и BaseAdmission остаётся обязательной.
        allowed = std::move(prefix);
        detour_group.reset();
        return false;
    }

    job.plan.base_wait.note(choice.action == Review::Action::Sync ? "peer_state" : "following", choice.peer);
    job.plan.grant_block.denied(traffic::GrantClock::now());
    for (const auto& link : chain) runner.traffic_wakeup_.watch(link.robot, choice.until);
    return true;
}
