#include "missions/FirstGrant.hpp"

#include <algorithm>
#include <spdlog/spdlog.h>

namespace passage = traffic::passage;

// Здесь только сравниваем пути. До ответа допуска рабочие резервы не меняются.
std::optional<MissionRunner::GroupPassage> MissionRunner::choose_group(
    const FirstGrant& request, const traffic::GateResult* choice) {
    const auto& [pass, graph, planner, candidate, base, issued, started] = request;
    const auto& check = pass.check;
    const auto compare = [&](const routing::Route* path, std::size_t clear) {
        if (!pass.passages) pass.passages.emplace(traffic_passages(pass.active));
        return opposing_group(graph, planner, candidate, check.opposing, *pass.passages,
            check.snapshot.occupants(), check.reservations.held(), check.now_ms, issued, path, clear);
    };
    if (!choice) return compare(nullptr, 0);
    if (!choice->detour || !choice->granted || choice->released_nodes <= base.nodes.size()) return {};

    const auto& path = *choice->detour;
    const auto clear = choice->released_nodes - base.nodes.size();
    // Последнее свободное место может закрыть выезд за следующим ребром.
    const auto count = std::min({path.edges.size(), clear + 1, traffic::GrantWindow::intersection_lookahead});
    const auto& robot = candidate.mission->robot_id;
    for (std::size_t i = 0; i < count; ++i) {
        const auto& from = graph.nodes[path.nodes[i]].id;
        const auto& to = graph.nodes[path.nodes[i + 1]].id;
        if (!opposing_lane(check.opposing, graph.map_id, from, to, robot).shared) continue;
        if (auto group = compare(&path, clear)) return group;

        // Без проверенного выхода разрешаем только подход. Будущий шаг
        // встречного робота сам по себе не откладывает разворот.
        GroupPassage approach{false, i == 0 ? 0 : i - 1, {}};
        const auto [begin, end] = check.opposing.equal_range({graph.map_id, to, from});
        if (std::any_of(begin, end, [&](const auto& pair) {
            const auto& c = pair.second;
            return c.mission->robot_id != robot && c.mission->current_step == static_cast<int>(c.step);
        })) approach.contested_edge = i;
        return approach;
    }
    return {};
}

// Слияние допускается только при свободном лидере и двух местах в бюджете.
passage::Lead MissionRunner::select_lead(const TurnPass& pass, const GroupPassage& group,
                                         bool detour_exit) const {
    const auto can_merge = [&] {
        if (!group.merge) return false;
        const auto& id = group.merge->lead.candidate.mission->id;
        return !passage_order_.postponed(id) && !pass.history.confirmations.contains(id);
    };
    const passage::Group options{group.peer.has_value(), detour_exit,
                                 can_merge()};
    return options.select(traffic::PassReservations::limit - pass.check.reservations.count());
}

MissionRunner::GroupResult MissionRunner::apply_group(
    const FirstGrant& request, GroupPassage& group, const routing::Route* detour,
    std::size_t edges, traffic::GrantWindow::PassageEdges shared, bool group_exit) {
    const auto& pass = request.pass;
    const auto& work = pass.check.reservations;
    const auto lead = select_lead(pass, group, detour && group_exit && edges);
    if (lead == passage::Lead::Ordinary) return {};

    GroupPassage::PeerGrant* peer = nullptr;
    if (lead == passage::Lead::Peer) peer = &*group.peer;
    if (lead == passage::Lead::Merge) peer = &group.merge->lead;
    const auto& first = peer ? peer->candidate : request.candidate;
    const auto decision = traffic::grant_decision(
        peer ? traffic::GrantKind::Extension : traffic::GrantKind::Detour, request.started,
        first.rank.wait_ms, first.step_attempt, first.plan->grant_block.sample());
    const bool queued = peer
        ? queue_extension(first, std::move(peer->route), decision, {.shared = peer->shared})
        : queue_detour(first, request.graph, request.current, *detour, edges, decision, shared);
    if (queued) {
        // Допуск мог укоротить base. Записываем маршрут из BaseManager до проверки соседа.
        pass.record(first);
        detour_waits_.erase(first.mission->id);
        if (!peer) pass.passages.reset();
        const auto stop = work.base(first.mission->robot_id).nodes.back();
        spdlog::info("[traffic] opposing group: {} goes first to {} ({})", first.mission->id,
                     request.graph.nodes[stop].id, peer ? "current route" : "detour");
        if (work.full()) return {.finished = true};
    }
    const auto reply = queued ? passage::Reply::Reserved : passage::Reply::Refused;
    switch (passage::after_group(lead, reply, detour && edges)) {
    case passage::Next::Compare: return {};
    case passage::Next::CheckApproach:
        pass.passages.reset();
        return {.approach_after = first.mission->id};
    case passage::Next::CheckMerge:
        pass.passages.reset();
        grant_merge_approach(request, *detour, *group.merge);
        break;
    case passage::Next::Finished: break;
    }
    return {.finished = true};
}

void MissionRunner::grant_merge_approach(const FirstGrant& request, const routing::Route& detour,
                                         const GroupPassage::MergeGrant& merge) {
    const auto& pass = request.pass;
    const auto& candidate = request.candidate;
    const auto& graph = request.graph;
    const auto& [count, guard] = merge.approach;
    const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, request.started,
        candidate.rank.wait_ms, candidate.step_attempt, candidate.plan->grant_block.sample());
    if (!traffic_gate_.detour_approach_clear(graph, pass.check.snapshot.occupants(),
            pass.check.reservations.held(), request.current, detour, count,
            [&](auto node) { return graph.nodes[node].id == guard.lane.back(); })) return;
    if (!queue_detour(candidate, graph, request.current, detour, count, decision, {}, guard)) return;
    const auto& leader = *merge.lead.candidate.mission;
    const auto stop = pass.check.reservations.base(leader.robot_id).nodes.back();
    spdlog::info("[traffic] merge: {} to {}, {} approaches {} against {}", leader.id, graph.nodes[stop].id,
                 candidate.mission->id, guard.lane.back(), guard.mission);
    pass.record(candidate);
    detour_waits_.erase(candidate.mission->id);
}
