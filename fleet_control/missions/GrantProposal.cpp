#include "missions/GrantWindowCheck.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/RollingRenewal.hpp"
#include <format>
#include <spdlog/spdlog.h>

using nlohmann::json;

void MissionRunner::GrantWindowCheck::report_no_stop() {
    if (!group || group->first) job.plan.base_wait.note("no_stop");
    // При нулевой выдаче сохраняем зависимость от встречной заявки.
    // Наличие выпущенной команды проверим после обработки всех предложений.
    if (job.at_boundary) {
        std::string_view blocker;
        // Включаем ребро после последней допустимой точки.
        for (std::size_t i = 0; i < std::min(next_edges.size(), clear + 1); ++i) {
            const auto lane = opposite(i);
            if (!lane.shared) continue;
            const auto* peer = lane.peer;
            if (!peer || !peer->mission->current_step ||
                peer->step != static_cast<std::size_t>(*peer->mission->current_step) ||
                runner.extensions_.contains(peer->mission->id) ||
                (!blocker.empty() && blocker != peer->mission->robot_id)) {
                blocker = {};
                break;
            }
            blocker = peer->mission->robot_id;
        }
        if (const auto owner = pass.inventory.find(blocker); owner != pass.inventory.end()) {
            if (!group || group->first) job.plan.base_wait.note("opposing", blocker);
            job.plan.grant_block.denied(traffic::GrantClock::now());
            pass.blocked.push_back({job.candidate, *owner->second, job.wanted.nodes.back(),
                std::format("no grant boundary on the opposing route of robot {}", blocker),
                true, true});
        }
    }
    if (first_denied_stop) {
        const auto index = *first_denied_stop;
        runner.stop_admitted(*job.mission, job.plan, job.step, next_nodes[index], index + 1 == next_nodes.size());
    }
}

bool MissionRunner::GrantWindowCheck::defer_detour() {

    // Повторная проверка не должна открыть новый срок на той же границе.
    if (detour && job.plan.following_review.expired(job.wanted, job.decision_tick)) return false;

    // Лидер уже получил резерв. Проверяем, куда теперь ведёт объезд уступающего.
    if (detour && job.at_boundary && !job.mission->transit_yield && job.mission->yield_from.empty() &&
        !reviewed.allowed.shorter_tail && (!group || !group->first)) {
        const auto safe_here = [&](auto node) {
            return job.can_wait(node) && runner.stop_admitted(*job.mission, job.plan, job.step, node, false, false);
        };
        const auto previous_until = job.plan.detour_review ? job.plan.detour_review->until : job.decision_tick;
        const auto* peer = traffic::FixedRouteGate::wait_before_detour(
            job.current, job.wanted, *detour, grant_edges, pass.reservations.held(), reviewed.timing, job.plan.detour_review, safe_here,
            group ? group->contested_edge : std::nullopt);
        if (peer) {
            const auto until = job.plan.detour_review->until;
            job.plan.base_wait.note("peer_state", peer->robot);
            runner.traffic_wakeup_.watch(peer->robot, until);
            job.plan.grant_block.denied(traffic::GrantClock::now());
            if (until != previous_until) {
                // Запоминаем идентификаторы до того, как dispatch завершит миссию.
                if (const auto* robot = runner.live_traffic_state(peer->robot)) {
                    job.plan.detour_review->mission_id = robot->mission_id();
                    job.plan.detour_review->order_id = robot->observed_order().order_id();
                }
                spdlog::info("[traffic] blocked detour: {} holds at {} for {}, budget {} ms",
                    job.mission->id, job.graph->nodes[job.current.nodes.back()].id, peer->robot,
                    std::chrono::ceil<std::chrono::milliseconds>(until - job.decision_tick).count());
            }
            return true;
        }
    }
    return false;
}

bool MissionRunner::GrantWindowCheck::check_renewal() {
    if (at_entry || !job.needs_uncontested_path) return true;
    if (!pass.passages) pass.passages.emplace(runner.traffic_passages(pass.active));
    const bool independent = reviewed.independent && !group && !detour && !common_approach &&
        !before_conflict && !rolling_junction && !shared.any() && !job.mission->transit_yield &&
        job.mission->yield_from.empty() && reviewed.movement.action == GrantRoute::Action::Extend &&
        !pass.branches.in_group(job.current);
    const traffic::RollingRenewal renewal{issued, next_nodes, grant_edges, clear, independent,
                                          reviewed.allowed.blocking_robot};
    const auto result = renewal.check(*job.graph, window, *pass.passages, job.mission->robot_id,
        [&] { return job.same_direction(next_nodes, 1); });
    runner.pass_trace_.renewal(job.mission->id, job.current, job.progress.revision(),
        job.graph->nodes[issued.back()].id, job.graph->nodes[next_nodes[grant_edges]].id, result);
    leader_renewal = result.action == traffic::RenewalCheck::Action::Forward;
    return result.action != traffic::RenewalCheck::Action::Hold;
}

bool MissionRunner::GrantWindowCheck::limit_approach() {
    if (!check_renewal()) return false;

    // Сравнение может только сократить штатную выдачу. Встречный
    // проезд, согласованный выезд группы и объезд сохраняют свои правила.
    const bool linked_direct = job.turn && pass.reservations.count() == pass.linked_at && !detour && !group &&
        !common_approach && !before_conflict && !rolling_junction && !pass.branches.in_group(job.current);
    if (linked_direct && job.turn->approach) {
        const auto end = job.turn->limit.edges.size() - job.current.edges.size();
        if (end && end <= grant_edges && job.can_wait(next_nodes[end]) && can_stop(end) &&
            std::ranges::none_of(std::views::iota(std::size_t{0}, end),
                [&](auto i) { return opposite(i).shared; })) {
            grant_edges = before_conflict = end;
            shared.reset();
            linked_approach = true;
        }
    }
    return crossing_clear(linked_direct);
}

bool MissionRunner::GrantWindowCheck::crossing_clear(bool linked_direct) {
    const auto scan = traffic::passage::scan_edges(grant_edges, group_exit);
    if (scan && job.current.reached + 1 == job.old_size && job.candidate.rank.wait_ms < 30'000) {
        const auto can_stage = [&](std::size_t i) {
            return (!i || !window.is_junction(next_nodes[i])) && job.can_wait(next_nodes[i]) &&
                runner.stop_admitted(*job.mission, job.plan, job.step, next_nodes[i], false, false);
        };
        const Crossing crossing{
            .request = reviewed.first_grant, .requests = pass.prepared.requests, .self = job.candidate_index,
            .approach = {window, issued, next_nodes, clear, std::cref(opposing_edge),
                [&](auto i) { return job.can_wait(next_nodes[i]); }, std::cref(can_stop), std::cref(can_stage)},
            .route = {next_nodes.first(scan + 1), next_edges.first(scan), job.remaining},
            .distant = grant_edges == clear ? distant_opponent : nullptr,
            .linked_peer = linked_direct && !job.turn->approach ? std::string_view{job.turn->peer} : std::string_view{},
            .wanted = job.wanted, .at_entry = at_entry, .in_group = group.has_value(),
            .at_boundary = job.at_boundary, .detour = detour.has_value()};
        if (auto yield = runner.check_crossings(crossing)) {
            grant_edges = yield->stop;
            if (yield->following_merge) {
                before_conflict = grant_edges ? yield->junction - 1 : 0;
                if (grant_edges) reviewed.grants_when_checked = pass.reservations.count();
                group.reset();
                at_entry = ordinary_entry;
                shared.reset();
                rolling_junction = false;
            }
        }
        if (pass.reservations.full() || !grant_edges) return false;
    }
    return true;
}

void MissionRunner::GrantWindowCheck::submit(bool ready) {
    const bool agreed = group_exit && group && !detour && group->order.has_value();
    const bool selected_exit = early && group_exit && group && !detour &&
        grant_edges == group->edge_limit && pass.reservations.count() == reviewed.grants_when_checked;
    if (selected_exit) {
        reviewed.allowed.detour = std::move(early->path);
        next_nodes = detour->nodes;
        next_edges = detour->edges;
        grant_edges = early->count;
        shared = early->shared;
        if (agreed) {
            auto& leader = group->order->sequence.front();
            // У съезда другая геометрия. Для него пересчитаем порядок заново.
            group->order->checked_exits = false;
            leader.edges.assign(next_edges.begin(), next_edges.begin() + grant_edges);
        }
    }
    enqueue(ready, agreed, selected_exit);
    keep_direct(ready, selected_exit);
}

void MissionRunner::GrantWindowCheck::enqueue(bool ready, bool agreed, bool selected_exit) {
    // Учитываем и перекрёсток за подходом, где встретятся заявки.
    auto bid = traffic::junction_bid(window, job.mission->map_id,
        {next_nodes.first(grant_edges + 1), next_edges.first(grant_edges), job.remaining},
        job.candidate.rank, ready, reviewed.entry_group.has_value());
    auto route = job.current;
    route.nodes.insert(route.nodes.end(), next_nodes.begin() + 1, next_nodes.begin() + grant_edges + 1);
    route.edges.insert(route.edges.end(), next_edges.begin(), next_edges.begin() + grant_edges);
    const auto decision = traffic::grant_decision(
        detour ? traffic::GrantKind::Detour : traffic::GrantKind::Extension,
        job.planning_started, job.candidate.rank.wait_ms, job.candidate.step_attempt, job.plan.grant_block.sample());
    std::optional<std::uint32_t> following_exit;
    // После чужой выдачи повторно проверим также ребро за остановкой.
    if (leader_renewal || common_approach || (reviewed.allowed.first_approach && following_allowed &&
        grant_edges < next_edges.size() && !job.can_wait(next_nodes[grant_edges]))) {
        following_exit = next_edges[grant_edges];
    }
    // Есть проверенная граница. Итог зависит от остальных выдач в этом проходе.
    job.plan.base_wait.note("clear_pending", {}, job.graph->nodes[route.nodes.back()].id);
    pass.bids.push_back(std::move(bid));
    pass.pending.push_back({&job.candidate, std::move(route), detour, decision,
                       group && group->first && (shared.any() || grant_edges == group->edge_limit),
                       approach_after, shared,
                       before_conflict, rolling_junction,
                       grant_edges < next_edges.size() ? std::optional{next_nodes[grant_edges + 1]} : std::nullopt,
                       following_exit, reviewed.grants_when_checked,
                       group_exit && grant_edges > traffic::GrantWindow::intersection_lookahead});
    // Смена версии до выдачи отменяет и предложение проезда за лидером.
    if (reviewed.continuation.applied() || reviewed.following_edges)
        pass.pending.back().review = reviewed.checked;
    if (!detour && grant_edges == reviewed.following_edges)
        pass.pending.back().queue_arrival = std::move(reviewed.queue_arrival);
    pass.pending.back().common_approach = common_approach;
    pass.pending.back().linked_approach = linked_approach && before_conflict == grant_edges &&
        pass.reservations.count() == pass.linked_at && grant_edges + job.old_size == job.turn->limit.nodes.size();
    pass.pending.back().selected_exit = selected_exit;
    pass.pending.back().branch_change = reviewed.allowed.branch_change || (selected_exit && !agreed);
    if (agreed)
        pass.pending.back().departure_order = std::move(group->order);
}

void MissionRunner::GrantWindowCheck::keep_direct(bool ready, bool selected_exit) {
    if (job.at_boundary && ready && !group && !detour && !reviewed.allowed.first_approach &&
        !job.mission->transit_yield && job.mission->yield_from.empty() && approach_after.empty() &&
        grant_edges >= 2 && grant_edges < clear && reviewed.allowed.released_nodes == job.wanted.nodes.size() &&
        !pass.bids.back().junctions.empty()) pass.pending.back().direct = std::move(job.wanted);
    // Сохраняем исходную цель только там, где разрешено ждать.
    // Срок ранее исчерпанного ожидания не начинаем заново.
    if (!selected_exit && detour && job.at_boundary && !reviewed.allowed.shorter_tail && !job.mission->transit_yield &&
        (!pass.bids.back().junctions.empty() || reviewed.allowed.bypassed_node) && job.can_wait(job.current.nodes.back()) &&
        (!runner.detour_waits_.contains(job.mission->id) || runner.detour_waits_.at(job.mission->id).until > job.decision_tick)) {
        if (!group && job.mission->yield_from.empty() && approach_after.empty())
            pass.pending.back().bypassed_node = reviewed.allowed.bypassed_node;
        pass.pending.back().direct = std::move(job.wanted);
    }
}
