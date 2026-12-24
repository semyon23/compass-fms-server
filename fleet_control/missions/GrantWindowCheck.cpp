#include "missions/GrantWindowCheck.hpp"
#include "traffic/GroupPassage.hpp"
#include "missions/WorkPoint.hpp"
#include <spdlog/spdlog.h>

using nlohmann::json;

void MissionRunner::GrantWindowCheck::run() {
    if (wait_for_pair()) return;
    choose_group_entry();
    const auto boundary = choose_boundary();
    try_common_approach();
    check_fork(boundary);
    if (deferred() || !apply_order()) return;
    if (!grant_edges) {
        report_no_stop();
        return;
    }
    if (defer_detour() || !limit_approach()) return;

    const bool ready = runner.ready_to_cross(*job.mission, job.plan, job.step, *job.graph, job.current);
    if (at_entry && !ready) {
        job.plan.base_wait.note("step_state");
        return;
    }
    submit(ready);
}

bool MissionRunner::GrantWindowCheck::wait_for_pair() {
    if (detour && reviewed.allowed.bypassed_node && job.at_boundary && !reviewed.detour_group) {
        auto pair_turn = pass.select_pair(job.candidate, *job.graph, job.wanted, reviewed.allowed, reviewed.timing);
        if (const auto* turn = runner.passage_order_.consider(job.mission->id, std::move(pair_turn), pass.follow_turn)) {
            const auto& pair = *turn->pair;
            const auto first = pair.review_only() ? std::string{} : turn->first().key;
            pass.capture.observe([&](json& f) {
                f["opposing_turn"] = {{"owner", turn->key}, {"leave", turn->leave},
                    {"peer", pair.b.key}, {"first", first},
                    {"left_ms", std::chrono::ceil<std::chrono::milliseconds>(turn->until - job.decision_tick).count()}};
            });
            spdlog::info("[traffic] opposing wait: {} and {} after {} at {}, first {}",
                job.wanted.key, pair.b.key, turn->key, job.graph->nodes[turn->exit_node].id,
                first.empty() ? "recheck" : first);
            pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
            return true;
        }
    }
    return false;
}

void MissionRunner::GrantWindowCheck::choose_group_entry() {
    ordinary_entry = reviewed.entry_group.has_value() || window.is_junction(next_nodes[1]);
    group = detour ? std::move(reviewed.detour_group) : reviewed.entry_group;
    if (!group && !reviewed.allowed.first_approach && !detour && (!job.needs_uncontested_path || ordinary_entry))
        group = runner.choose_group(reviewed.first_grant);
    group_exit = group && group->first && group->shared.any();
    at_entry = ordinary_entry || group_exit;
    clear = order_limit(false).checked_edges(job.old_size, reviewed.movement.edges,
        reviewed.allowed.free_nodes, reviewed.movement.replace_tail);
    distant_opponent = distant();
}

traffic::BoundaryOrder MissionRunner::GrantWindowCheck::order_limit(bool clears_future) const {
    traffic::BoundaryOrder order{.at_entry = at_entry, .clears_future = clears_future};
    if (group) order.group = {group->first, group->edge_limit, group->shared};
    return order;
}

auto MissionRunner::GrantWindowCheck::opposite(std::size_t edge) const -> OpposingLane {
    return runner.opposing_lane(pass.opposing, job.graph->map_id, job.graph->nodes[next_nodes[edge]].id,
                         job.graph->nodes[next_nodes[edge + 1]].id, job.mission->robot_id);
}

auto MissionRunner::GrantWindowCheck::distant() const -> const GrantCandidate* {
    // Сравниваем только полный проезд до цели от подтверждённой остановки.
    if (reviewed.allowed.first_approach || group || !job.at_boundary || detour || clear != next_edges.size() ||
        clear > traffic::GrantWindow::intersection_lookahead) return nullptr;
    const auto* peer = opposite(clear - 1).peer;
    if (!peer || !runner.clears_before_next_step(*job.graph, *job.timed, *peer, next_edges, pass.now)) return nullptr;
    for (std::size_t i = 0; i + 1 < clear; ++i) {
        const auto lane = opposite(i);
        if (lane.shared && (!lane.peer || lane.peer->mission != peer->mission ||
            lane.peer->step != peer->step)) return nullptr;
    }
    return peer;
}

bool MissionRunner::GrantWindowCheck::parking(std::size_t i) const {
    const bool ok = runner.stop_admitted(*job.mission, job.plan, job.step, next_nodes[i], i + 1 == next_nodes.size(), false);
    pass.capture.observe([&](json& f) { f["parking"][std::to_string(i)] = ok; });
    return ok;
}

bool MissionRunner::GrantWindowCheck::stop_allowed(std::size_t i) {
    if (!order_limit(distant_opponent != nullptr).allows(i, next_edges.size(), clear, opposing_edge)) return false;
    const bool ok = parking(i);
    if (!ok && !first_denied_stop) first_denied_stop = i;
    return ok;
}

traffic::BaseBoundary MissionRunner::GrantWindowCheck::choose_boundary() {
    const auto followers = [&](std::size_t i) {
        const auto from = i ? next_nodes[i - 1] : issued[issued.size() - 2];
        const auto holder = i ? std::string_view{} : std::string_view{job.mission->robot_id};
        const bool ok = pass.passages && pass.passages->only_followers(job.mission->map_id,
            job.graph->nodes[next_nodes[i]].id, job.graph->nodes[from].id, holder);
        pass.capture.observe([&](json& f) { f["rolling_followers"][std::to_string(i)] = ok; });
        return ok;
    };
    const auto shared_node = [&](std::size_t i) {
        return pass.passages && pass.passages->can_wait_following(job.graph->map_id, job.graph->nodes[next_nodes[i]].id,
            job.mission->robot_id, {job.graph->nodes[next_nodes[i - 1]].id, job.graph->nodes[next_nodes[i + 1]].id});
    };
    const auto rolling_goal = [&] {
        return work_point::move_only(*job.mission) && runner.stop_admitted(*job.mission, job.plan, job.step,
            next_nodes.back(), true, false, nullptr, PointCheck::Rolling);
    };
    // Полная заявка остаётся здесь. Расчёту границы нужны только выход и общие рёбра.
    const auto early_exit = [&](const traffic::BoundaryTest& safe) -> std::optional<traffic::GrantWindow::Passage> {
        if (!pass.passages) pass.passages.emplace(runner.traffic_passages(pass.active));
        group = runner.early_passage(*job.graph, *job.timed, job.candidate, {next_nodes, next_edges, 0},
                              clear, *pass.passages, pass.snapshot.occupants(), pass.reservations.held(), pass.opposing, safe, pass.now);
        if (!group) return {};
        return traffic::GrantWindow::Passage{group->edge_limit, group->shared};
    };
    const auto ready_for_entry = [&] { return runner.ready_to_cross(*job.mission, job.plan, job.step, *job.graph, job.current); };
    const traffic::BoundaryRequest request{
        .issued = issued, .path = {next_nodes, next_edges, job.remaining}, .clear = clear, .order = order_limit(distant_opponent != nullptr),
        .detour = detour.has_value(), .first_approach = reviewed.allowed.first_approach,
        .allow_following_approach = job.allow_following_approach,
        .waiting_for_release = job.progress.waiting_for_release(), .at_boundary = job.at_boundary,
        .allow_through = !job.mission->transit_yield && job.mission->yield_from.empty()};
    const auto boundary = traffic::choose_boundary(window, request, {
        .can_wait = std::cref(job.can_wait), .parking = [this](auto i) { return parking(i); }, .opposing = opposing_edge,
        .following = [&](auto i) { return job.same_direction(next_nodes, i); },
        .ready = std::cref(ready_for_entry), .only_followers = std::cref(followers),
        .shared_node = std::cref(shared_node), .rolling_goal = std::cref(rolling_goal),
        .early_exit = std::cref(early_exit)});
    following_allowed = request.following_allowed();
    use_boundary(boundary);
    return boundary;
}

void MissionRunner::GrantWindowCheck::use_boundary(const traffic::BaseBoundary& boundary) {
    using BoundaryKind = traffic::BaseBoundary::Kind;
    if (boundary.kind == BoundaryKind::Early) group_exit = at_entry = true;
    pass.capture.observe([&](json& f) {
        if (boundary.kind == BoundaryKind::RollingGoal) f["rolling_point"] = true;
        if (boundary.kind == BoundaryKind::Through) f["through_passage"] = true;
        if (boundary.kind == BoundaryKind::Early) {
            f["early_clearance"] = true;
            if (group->peer_stop) f["peer_stop"] = job.graph->nodes[*group->peer_stop].id;
        }
    });
    grant_edges = boundary.edges;
    shared = boundary.shared;
    before_conflict = boundary.before_conflict;
    rolling_junction = boundary.rolling();
    first_denied_stop = boundary.first_denied_stop;
}

void MissionRunner::GrantWindowCheck::try_common_approach() {
    if (!grant_edges && detour && !group && job.at_boundary && !job.mission->transit_yield) {
        // Сначала обычная очередь. Только при нулевой выдаче проверяем,
        // можно ли проехать общую часть без замены horizon.
        pass.capture.observe([](json& f) { f["check_common_approach"] = true; });
        if (auto approach = traffic::FixedRouteGate::common_approach(
                window, job.current, job.wanted, reviewed.allowed, [&](auto i) { return opposite(i).shared; },
                [&](auto i) { return job.same_direction(next_nodes, i) && can_stop(i); })) {
            // Переключаем обе ссылки до уничтожения маршрута объезда.
            next_nodes = direct_nodes;
            next_edges = direct_edges;
            reviewed.allowed = std::move(*approach);
            clear = grant_edges = reviewed.allowed.released_nodes - job.old_size;
            common_approach = true;
        }
    }
}

void MissionRunner::GrantWindowCheck::check_fork(const traffic::BaseBoundary& boundary) {
    // После остановки проверяем путь, очередь и выезд ещё раз.
    const bool check_loop = job.local_departure && job.plan.traffic_detours[job.step] &&
        job.candidate.step_attempt == 1 && !job.at_boundary && !job.stage_first_base &&
        !job.mission->transit_yield && !group && !detour && grant_edges >= 2;
    hold_branch = reviewed.allowed.hold_before_fork(grant_edges, group.has_value());
    hold_for_review = hold_branch || (check_loop && traffic::FixedRouteGate::review_departure_loop(
        window, job.current, job.wanted, reviewed.allowed, grant_edges, [&](auto i) {
            return (i + 1 == next_nodes.size() || job.can_wait(next_nodes[i])) && can_stop(i);
        }));
    pass.capture.window(distant_opponent != nullptr, check_loop, hold_branch, hold_for_review ? 0 : grant_edges,
                   shared, before_conflict, boundary.rolling_checked, group, group_exit,
                   detour ? reviewed.timing.waiting : nullptr, pass.branches.orders);
}
