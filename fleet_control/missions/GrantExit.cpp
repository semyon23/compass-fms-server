#include "missions/GrantWindowCheck.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/JointBase.hpp"
#include <spdlog/spdlog.h>

using nlohmann::json;

bool MissionRunner::GrantWindowCheck::deferred() {
    // Свободное ребро может вести на перекрёсток без выезда.
    // Сохраняем очередь группы и запланированную проверку у развилки.
    if (!group && !hold_for_review &&
        reviewed.continuation.request_yield(reviewed.allowed, grant_edges) && reviewed.wait_for_yield()) {
        pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
        return true;
    }
    // Повторно проверяем ограничение по фактической длине выдачи.
    if (detour && !hold_for_review && grant_edges &&
        traffic::FollowingReview::allows_queue_review(group, grant_edges) && reviewed.hold_queue(grant_edges)) {
        pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
        return true;
    }
    if (wait_for_group() || try_joint_exit()) return true;
    find_early_exit();
    // После выбора границы используем актуальную группу этого окна.
    // При нулевой выдаче срок ожидания не запускаем.
    const bool following = detour && !hold_for_review && grant_edges &&
        reviewed.review_following(grant_edges, group);
    pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
    if (following) return true;
    if (hold_for_review) {
        if (hold_branch && reviewed.timing.branch && job.candidate.rank.wait_ms < traffic::DetourTiming::max_exit_wait) {
            // Повторный State сохраняет исходный срок на этой границе.
            const auto left = traffic::DetourTiming::max_exit_wait - job.candidate.rank.wait_ms;
            runner.traffic_wakeup_.watch(reviewed.allowed.blocking_robot, pass.tick + std::chrono::milliseconds(left));
        }
        job.plan.base_wait.note("review");
        return true;
    }
    return false;
}

bool MissionRunner::GrantWindowCheck::wait_for_group() {
    // Встречная заявка появилась на прямом пути. Проверяем также
    // свободный объезд, если ранее уже выбрали порядок выезда.
    const bool check_order = detour && !reviewed.allowed.wait && !reviewed.timing.transit_clearance && !group &&
        reviewed.timing.waiting && job.candidate.step_attempt == 1 && job.mission->yield_from.empty() &&
        pass.branches.orders.contains(reviewed.timing.waiting->blocker);
    const bool simple_exit = group && group_exit && !group->peer && !group->joint && !group->merge;
    if (!detour || !grant_edges || (!check_order && !simple_exit) || !job.at_boundary ||
        job.mission->transit_yield || !reviewed.allowed.bypassed_node ||
        *reviewed.allowed.bypassed_node >= job.wanted.nodes.size() || pass.branches.turns.contains(job.mission->id))
        return false;

    const auto blocked = job.wanted.nodes[*reviewed.allowed.bypassed_node];
    const auto& held = pass.reservations.held();
    const auto leader = std::ranges::find_if(held, [&](const auto& base) {
        return base.map == job.current.map && base.robot != job.current.robot &&
            std::ranges::contains(std::span(base.nodes).subspan(base.reached), blocked);
    });
    if (leader == held.end()) return false;
    std::vector<traffic::ReadyPassage> peers;
    runner.has_ready_opposing(*job.graph, *job.mission, pass.opposing, direct_nodes, pass.now, &peers);
    runner.has_ready_opposing(*job.graph, *job.mission, pass.opposing, next_nodes.first(grant_edges + 1), pass.now, &peers);

    // Ближние встречные могут быть только частью ранее согласованной очереди.
    const bool following = group && !group->order && !group->retained_order && !peers.empty();
    const auto saved = pass.branches.orders.find(leader->robot);
    if (following && saved != pass.branches.orders.end() &&
        std::ranges::any_of(saved->second.sequence, [&](const auto& e) { return e.matches(job.wanted); })) {
        if (!reviewed.wait_in_order(saved->second, *leader, peers, grant_edges)) return false;
    } else {
        const auto* order = check_order ? &pass.branches.orders.at(reviewed.timing.waiting->blocker) : nullptr;
        const auto until = following ? reviewed.following_group(*leader) : std::nullopt;
        auto proposal = traffic::group_detour(window, {job.wanted, job.candidate.rank}, *detour, grant_edges,
            *leader, reviewed.timing.observe(*leader), peers, job.decision_tick, job.can_wait, order,
            reviewed.timing.waiting, until);
        const auto* turn = runner.passage_order_.consider(job.mission->id, std::move(proposal), pass.follow_turn);
        if (!turn) return false;
        record_group_wait(*turn, until.has_value());
    }
    pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
    return true;
}

void MissionRunner::GrantWindowCheck::record_group_wait(const traffic::GroupTurn& turn, bool following) {
    pass.capture.observe([&](json& f) {
        f["group_wait"] = {{"leader", turn.key}, {"leave", turn.leave},
            {"peers_first", turn.peer.has_value()}, {"yielding", turn.yielding},
            {"first", turn.first().key}, {"exit", turn.first().nodes.back()},
            {"finish_ms", {turn.detour.finish, turn.direct.finish, turn.peers_first.finish}}};
        if (turn.order) f["group_wait"]["departure_order"] = true;
        if (following) {
            f["group_wait"]["following"] = true;
            f["group_wait"]["wait_ms"] = {turn.detour.wait, turn.direct.wait, turn.peers_first.wait};
        }
    });
    spdlog::info("[traffic] group wait: {} for {} to {} (detour/direct/others {} / {} / {} ms)",
        job.mission->id, turn.key, job.graph->nodes[turn.exit_node].id,
        turn.detour.finish, turn.direct.finish, turn.peers_first.finish);
}

bool MissionRunner::GrantWindowCheck::try_joint_exit() {
    if (detour && group_exit && grant_edges && group->joint) {
        const auto& [c, paths, ready] = *group->joint;
        const auto& m = *c.mission;
        const auto& base = runner.traffic_routes_.at(m.robot_id);
        const auto approach = std::span(detour->nodes).first(paths.approach + 1);
        const bool eligible = !runner.extensions_.contains(m.id) && !pass.history.confirmations.contains(m.id) &&
            !runner.passage_order_.postponed(m.id) &&
            !runner.joint_cycle_.blocker({*job.graph, pass.snapshot.occupants()}, job.mission->robot_id, approach);
        if (eligible && !ready && pass.history.defer_once(job.mission->id, reviewed.here)) {
            runner.joint_cycle_.hold(job.current, approach);
            runner.passage_order_.postpone(m.id, traffic::PassageOrder::Wait::Approach);
            runner.passage_order_.postpone(job.mission->id, traffic::PassageOrder::Wait::Approach);
            job.plan.base_wait.note("peer_state", m.robot_id);
            pass.capture.observe([&](json& f) { f["await_step"] = m.id; });
            pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
            return true;
        }
        const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, job.planning_started,
            c.rank.wait_ms, c.step_attempt, c.plan->grant_block.sample());
        const auto exit = eligible && ready
            ? pass.turn_pass.detour(c, *job.graph, base, paths.side, paths.exit_edges, decision)
            : traffic::BaseResult{};
        if (exit) {
            // При отказе бокового выезда подъезд остаётся свободным.
            runner.joint_cycle_.hold(job.current, approach);
            runner.passage_order_.postpone(job.mission->id, traffic::PassageOrder::Wait::Approach);
            pass.history.expect_approach(job.mission->id, traffic::JointApproach{reviewed.here, runner.mission_stream_epoch_,
                m.id, exit->route.key, exit->command.request().revision(), {*detour, paths.approach}});
            spdlog::info("[traffic] joint passage: {} to {} before {} approaches {}",
                m.id, job.graph->nodes[exit->route.nodes.back()].id, job.mission->id,
                job.graph->nodes[next_nodes[paths.approach]].id);
            job.plan.base_wait.note("peer_state", m.robot_id);
            pass.capture.observe([&](json& f) { f["joint_exit"] = m.id; });
            pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
            return true;
        }
    }
    return false;
}

bool MissionRunner::GrantWindowCheck::admitted_exit(const routing::Route& path, std::size_t end) const {
    const auto stop = path.nodes[end];
    if (!job.can_wait(stop) || !runner.stop_admitted(*job.mission, job.plan, job.step, stop, false, false) ||
        !traffic::GrantWindow::opposing_stop_allowed(end, path.edges.size(), false,
            [&](auto i) { return runner.opposing_lane(pass.opposing, job.graph->map_id,
                job.graph->nodes[path.nodes[i]].id, job.graph->nodes[path.nodes[i + 1]].id,
                job.mission->robot_id).shared; })) return false;
    // Проверяем и продолжение, но резервируем только до съезда.
    auto trial = job.current;
    trial.nodes.insert(trial.nodes.end(), path.nodes.begin() + 1, path.nodes.end());
    trial.edges.insert(trial.edges.end(), path.edges.begin(), path.edges.end());
    if (!runner.traffic_gate_.check(*job.graph, pass.snapshot.occupants(), pass.reservations.held(), trial).granted) return false;
    trial.nodes.resize(job.old_size + end);
    trial.edges.resize(trial.nodes.size() - 1);
    return runner.with_joint_exits(*job.graph, job.mission->robot_id, [&](auto& router, auto fleet, auto exits) {
        return !traffic::joint_base_issue(*job.graph, router, fleet, runner.traffic_routes_,
                                          std::span(&trial, 1), exits);
    });
}

void MissionRunner::GrantWindowCheck::find_early_exit() {
    const auto admitted = [this](const auto& path, auto end) { return admitted_exit(path, end); };
    if (!hold_for_review && group_exit && !detour && reviewed.detour_router &&
        grant_edges == group->edge_limit && pass.reservations.count() == reviewed.grants_when_checked &&
        job.candidate.step_attempt == 1 && can_replan_actions(job.actions) &&
        !job.mission->transit_yield && job.mission->yield_from.empty()) {
        const traffic::AlternativeRequest request{*job.graph, *reviewed.detour_router, job.current, job.wanted, shared};
        if (group->order) {
            early = Routes::earlier_exit(request, window, pass.snapshot.occupants(), *group->order, pass.exit_budget, admitted);
        } else if (pass.exit_budget && shared.count() >= 2 && !group->peer && !group->joint &&
                   !group->merge && !job.plan.detour_review &&
                   pass.branches.allows(*job.mission, job.step, job.current, job.plan.service_turn)) {
            early = Routes::joint_exit(request, window, pass.snapshot.occupants(), grant_edges,
                                       pass.preview(*job.graph), pass.exit_budget, admitted);
        }
        if (early) pass.capture.observe([&](json& f) {
            f["group_exit_candidate"] = {{"nodes", early->path.nodes}, {"count", early->count},
                                         {"shared", early->shared.to_ullong()}};
        });
    }
}

bool MissionRunner::GrantWindowCheck::apply_order() {
    if (group && !group->first) job.plan.base_wait.note("queue", group->lead_robot);
    // Сначала устанавливаем резерв лидера. Общая очередь видит результат допуска.
    if (group) {
        const auto result = runner.apply_group(reviewed.first_grant, *group, detour ? &*detour : nullptr,
                                        grant_edges, shared, group_exit);
        if (pass.reservations.full() || result.finished) return false;
        approach_after = result.approach_after;
    }
    return true;
}
