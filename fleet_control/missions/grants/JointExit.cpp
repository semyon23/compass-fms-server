#include "missions/GrantWindowCheck.hpp"
#include <spdlog/spdlog.h>
#include "missions/DepartureReview.hpp"
#include "missions/grants/JointStart.hpp"
#include "missions/grants/ProposalReview.hpp"

std::optional<MissionRunner::GroupPassage::JointGrant> MissionRunner::DepartureReview::joint_exit(
        const GrantCandidate& leader, const GrantCandidate& peer, const routing::Route& detour,
        std::size_t edges, const traffic::PassReservations& reservations) const {
    const auto& m = *peer.mission;
    const auto& near = reservations.base(m.robot_id);
    const auto& far = reservations.base(leader.mission->robot_id);
    if (near.nodes.size() != 1 || !near.edges.empty() || m.current_step != static_cast<int>(peer.step) || m.transit_yield ||
        m.priority != leader.mission->priority || peer.rank.score != leader.rank.score ||
        peer.step_attempt != 1 || !can_replan_actions(m.steps.at(peer.step).actions)) return {};

    const auto& graph = scene.graph;
    const auto& move = peer.plan->progress.at(peer.step);
    const bool ready = runner.at_tail_boundary(m, *peer.plan, peer.step, graph);
    if (!ready) {
        const auto* state = runner.live_traffic_state(m.robot_id);
        if (!traffic::TrafficSnapshot::usable_at(state, now_ms) ||
            peer.plan->status_instance != runner.mission_stream_instance_ ||
            move.last_node_id() != graph.nodes.at(near.nodes.back()).id ||
            !traffic::awaiting_joint_start(graph, m.id, peer.step, move, *state)) return {};
    }

    // Не исключаем старый horizon из общего снимка. Исключение действует
    // только при поиске будущей точки остановки после смены пути встречного.
    const auto admit = [&](std::span<const traffic::ProtectedRoute> routes) {
        return ProposalReview::compatible(runner, graph, reservations, routes);
    };
    auto paths = traffic::joint_passage(graph, router, planner.grant_window, passages,
        far, detour, edges, near, peer.plan->edges[peer.step], admit);
    if (!paths || !runner.stop_admitted(m, *peer.plan, peer.step,
            paths->side.nodes[traffic::JointPassage::exit_edges], false, false) ||
        !runner.stop_admitted(*leader.mission, *leader.plan, leader.step,
            detour.nodes[paths->approach], false, false)) return {};
    return GroupPassage::JointGrant{peer, std::move(*paths), ready};
}

bool MissionRunner::GrantWindowCheck::try_joint_exit() {
    if (!detour || !group_exit || !grant_edges || !group->joint) return false;
    const auto& [peer, paths, ready] = *group->joint;
    const auto& m = *peer.mission;
    const auto approach = std::span(detour->nodes).first(paths.approach + 1);
    if (runner.extensions_.contains(m.id) || pass.history.confirmations.contains(m.id) ||
        runner.passage_order_.postponed(m.id) ||
        runner.joint_cycle_.blocker({*job.graph, pass.snapshot.occupants()}, job.mission->robot_id, approach))
        return false;

    // Если изменился снимок, не применяем ни одну из сравнивавшихся границ.
    if (pass.reservations.count() != reviewed.grants_when_checked) {
        job.plan.base_wait.note("recheck");
        pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
        return true;
    }

    if (!ready) {
        if (!pass.history.defer_once(job.mission->id, reviewed.here)) return false;
        runner.passage_order_.postpone(m.id, traffic::PassageOrder::Wait::Approach);
        pass.capture.observe([&](nlohmann::json& f) { f["await_step"] = m.id; });
    } else {
        const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, job.planning_started,
            peer.rank.wait_ms, peer.step_attempt, peer.plan->grant_block.sample());
        const auto& base = pass.reservations.base(m.robot_id);
        const auto exit = pass.turn_pass.detour(peer, *job.graph, base, paths.side, paths.exit_edges, decision);
        if (!exit) return false;

        // Сохраняем только подсказку. Вторая команда требует подтверждения
        // этой ревизии и новой проверки остановки на следующем снимке.
        if (exit->route.edges.size() == paths.exit_edges)
            pass.history.expect_approach(job.mission->id, traffic::JointApproach{reviewed.here,
                runner.mission_stream_epoch_, m.id, exit->route.key, exit->command.request().revision(),
                {*detour, paths.approach}, job.current.robot, exit->route.robot});
        spdlog::info("[traffic] joint passage: {} to {} before {} approaches {}",
            m.id, job.graph->nodes[exit->route.nodes.back()].id, job.mission->id,
            job.graph->nodes[next_nodes[paths.approach]].id);
        pass.capture.observe([&](nlohmann::json& f) { f["joint_exit"] = m.id; });
    }
    runner.joint_cycle_.hold(job.current, approach);
    runner.passage_order_.postpone(job.mission->id, traffic::PassageOrder::Wait::Approach);
    job.plan.base_wait.note("peer_state", m.robot_id);
    pass.capture.finish(*job.graph, next_nodes, pass.opposing, job.mission->robot_id);
    return true;
}
