#include "missions/TurnPass.hpp"

#include "alarms/AlarmEngine.hpp"
#include "traffic/Deadlock.hpp"
#include "traffic/TrafficWarnings.hpp"

#include <spdlog/spdlog.h>

void MissionRunner::resolve_waits(const TurnPass& pass, std::span<const BlockedGrant> blocked,
                                  traffic::GrantTime tick) {
    std::vector<traffic::WaitEdge> waits;
    waits.reserve(blocked.size());
    for (const auto& item : blocked) {
        const auto& job = *item.candidate.mission;
        waits.push_back({job.robot_id, item.owner.robot, job.map_id, item.can_replace_tail,
                         item.opposing_stop, extensions_.contains(job.id) || passage_order_.postponed(job.id)});
    }
    const auto review = deadlocks_.review(waits, tick);
    if (review.pair) {
        const auto& pair = *review.pair;
        try_maneuver(pass, blocked[pair.index[0]], blocked[pair.index[1]], pair.check_next_goal);
    }

    // Только теперь известен результат допуска. Отказ оставляет робота в ожидании.
    publish_waits(pass.check.ordered);
    traffic::TrafficWarnings warnings;
    for (std::size_t i = 0; i < blocked.size(); ++i) {
        const auto& item = blocked[i];
        const auto& c = item.candidate;
        const auto& job = *c.mission;
        warnings.observe({.mission = job.id, .robot = job.robot_id,
            .node = c.plan->progress[c.step].last_node_id(), .reason = item.reason,
            .wait_ms = c.rank.wait_ms, .cyclic = review.cyclic[i],
            .blocker_stopped = item.owner.stationary, .blocker_busy = item.owner.has_mission,
            .issued = extensions_.contains(job.id)});
    }
    traffic_alarms_->set_traffic_warnings(warnings.entries());
}

void MissionRunner::try_maneuver(const TurnPass& pass, const BlockedGrant& a, const BlockedGrant& b,
                                  bool check_next_goal) {
    const auto* graph = maps_.find(a.candidate.mission->map_id);
    const auto* timed = maps_.timed_detour(graph->map_id);
    if (!pass.passages) pass.passages.emplace(traffic_passages(pass.active));
    const auto request = [&](const BlockedGrant& wait) {
        const auto& c = wait.candidate;
        const auto* mission = c.mission;
        std::optional<std::uint32_t> next_goal;
        // На встречном участке оба робота должны сохранить выезд к следующей цели.
        if (check_next_goal) {
            const auto next = next_moving_step(*c.plan, c.step);
            if (next < c.plan->routes.size())
                next_goal = graph->find_node(c.plan->routes[next].back()).value();
        }
        return traffic::DeadlockRequest{traffic_routes_.at(mission->robot_id), wait.goal,
            mission->priority, c.rank.wait_ms, [&, mission](auto node) {
                return !timed->grant_window.inside_corridor(node) &&
                    pass.passages->can_wait(mission->map_id, graph->nodes[node].id, mission->robot_id);
            }, next_goal};
    };

    const auto started = traffic::GrantClock::now();
    const std::array pair{request(a), request(b)};
    const auto move = traffic::plan_deadlock_move(*graph, maps_.default_speed(), traffic_gate_,
        pass.check.snapshot.occupants(), pass.check.reservations.held(), pair);
    if (!move) return;

    const auto& selected = move->participant == 0 ? a.candidate : b.candidate;
    const auto decision = traffic::grant_decision(traffic::GrantKind::Deadlock, started,
        selected.rank.wait_ms, selected.step_attempt, selected.plan->grant_block.sample());
    if (!queue_detour(selected, *graph, pair[move->participant].base, move->route, move->grant_edges, decision))
        return;

    pass.record(selected);
    detour_waits_.erase(selected.mission->id);
    spdlog::info("[traffic] mission {}: reserved deadlock maneuver to {}", selected.mission->id,
                 graph->nodes[traffic_routes_.at(selected.mission->robot_id).nodes.back()].id);
}
