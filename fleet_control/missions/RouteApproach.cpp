#include "missions/GrantRoute.hpp"
#include "fleet/Availability.hpp"
#include "traffic/SideExit.hpp"
#include "traffic/JunctionApproach.hpp"
#include <spdlog/spdlog.h>

using nlohmann::json;

void MissionRunner::GrantRoute::check_previous_approach() {
    // После подтверждения бокового выезда повторно проверяем подъезд.
    // Если прямой путь уже свободен, оставляем обычную выдачу.
    if (auto it = pass.previous.find(job.mission->id); it != pass.previous.end() && job.at_boundary &&
        !allowed.wait && (!allowed.granted || allowed.detour)) {
        auto& hint = it->second;
        auto& [path, count] = hint.approach;
        const auto* other = runner.missions_.find(hint.peer);
        if (other && other->state == "RUNNING" && other->current_step &&
            !runner.extensions_.contains(hint.peer) && runner.plans_.contains(hint.peer) &&
            runner.traffic_routes_.contains(other->robot_id) && *other->current_step >= 0 &&
            static_cast<std::size_t>(*other->current_step) < runner.plans_.at(hint.peer).progress.size() &&
            hint.matches(here, runner.mission_stream_epoch_, runner.traffic_routes_.at(other->robot_id),
                runner.plans_.at(hint.peer).progress.at(*other->current_step).confirmed_revision()) &&
            path.nodes.back() == job.wanted.nodes.back() &&
            (!allowed.detour || path.seconds <= allowed.detour->seconds) &&
            runner.traffic_gate_.detour_approach_clear(*job.graph, pass.snapshot.occupants(), pass.reservations.held(), job.current, path, count, job.can_wait)) {
            propose_approach(std::move(hint.approach));
        }
    }
}

void MissionRunner::GrantRoute::propose_approach(routing::Approach approach) {
    // Одинаковая проверка окна и очереди для сохранённого и пересчитанного пути.
    allowed = {.granted = true, .released_nodes = job.old_size + approach.released_edges,
               .detour = std::move(approach.route)};
    detour_group = runner.choose_group(first_grant, &allowed);
    pass.capture.observe([&](json& f) {
        f["joint_approach"] = {{"nodes", allowed.detour->nodes}, {"edges", allowed.detour->edges},
                               {"released", approach.released_edges}};
    });
}

void MissionRunner::GrantRoute::check_service_turn() {
    // Повторяем проверку после State нового шага. Сохраняем согласованное ожидание.
    if (job.stage_first_base && detour_router && !allowed.granted && !allowed.wait &&
        !allowed.detour && job.plan.service_turn && job.plan.service_turn->key == job.wanted.key) {
        const auto protection = runner.departure_protection(*job.graph, pass.active, job.mission->robot_id);
        const auto parked = runner.terminal_stops(*job.graph, pass.snapshot.occupants());
        const traffic::ServiceDepartureLimits limits{job.timed->grant_window, parked, protection.exits,
            [&](auto node) { return !std::ranges::contains(protection.goals, node) && job.can_wait(node); }};
        if (auto turn = traffic::service_turn(*job.graph, *detour_router, job.wanted, pass.snapshot.occupants(),
                                             pass.reservations.held(), limits, &*job.plan.service_turn)) {
            const auto count = turn->released_edges;
            allowed = {.granted = true, .reason = "checked departure from shared point",
                       .released_nodes = job.old_size + count, .detour = std::move(turn->route)};
            // Встречная очередь и проверка перед записью команды остаются общими.
            detour_group = runner.choose_group(first_grant, &allowed);
            pass.capture.observe([&](json& f) {
                f["service_turn"] = {{"edges", allowed.detour->edges}, {"released", count}};
            });
        }
    }
}

bool MissionRunner::GrantRoute::wait_for_yield() {
    if (!runner.try_transit_yield(job.candidate, *job.graph, pass.active, pass.snapshot.occupants(), pass.reservations.held(), job.wanted, allowed,
                           pass.now, pass.searched_transit_yield)) return false;
    job.plan.base_wait.note("peer_state", allowed.blocking_robot);
    runner.traffic_wait_reason_[job.mission->id] = "waiting for confirmed transit clearance";
    pass.capture.observe([](json& f) { f["wait_for_transit_yield"] = true; });
    return true;
}

bool MissionRunner::GrantRoute::request_yield() {
    movement = continuation.decide(allowed);
    if (allowed.wait) {
        if (movement.until) runner.traffic_wakeup_.watch(movement.peer, *movement.until);
        if (timing.transit_clearance && allowed.wait->blocker_key == timing.transit_clearance->base)
            runner.detour_waits_.erase(job.mission->id);
        else
            runner.detour_waits_.insert_or_assign(job.mission->id, *allowed.wait);
    }
    if (movement.action == Action::RequestYield) {
        if (wait_for_yield()) {
            pass.capture.finish(*job.graph, job.wanted.nodes, pass.opposing, job.mission->robot_id);
            return true;
        }
        // Уступка не началась. Сохраняем результат проверки пути и доступный объезд.
        movement = continuation.travel(allowed);
    }
    return false;
}

bool MissionRunner::GrantRoute::try_side_exit() {
    if (!allowed.granted && detour_router && !job.stage_first_base && !job.plan.traffic_detours[job.step] &&
        !job.mission->transit_yield && runner.ready_to_cross(*job.mission, job.plan, job.step, *job.graph, job.current)) {
        // При занятой цели проверяем боковой выход с ближайшего
        // перекрёстка. Дальнейший путь передаётся как horizon.
        const auto& window = job.timed->grant_window;
        auto approach = traffic::side_exit_approach(*job.graph, *detour_router, window, pass.snapshot.occupants(), pass.reservations.held(),
            job.wanted, allowed, [&](auto node) {
                return job.can_wait(node) && runner.stop_admitted(*job.mission, job.plan, job.step, node, false, false);
            });
        if (approach) {
            auto& path = approach->route;
            const auto edges = approach->released_edges;
            auto route = job.current;
            route.nodes.insert(route.nodes.end(), path.nodes.begin() + 1, path.nodes.begin() + edges + 1);
            route.edges.insert(route.edges.end(), path.edges.begin(), path.edges.begin() + edges);
            pass.bids.push_back(traffic::junction_bid(window, job.mission->map_id,
                {std::span(path.nodes).first(edges + 1), std::span(path.edges).first(edges), 0},
                job.candidate.rank, true));
            pass.capture.observe([&](json& f) {
                f["side_exit"] = {{"nodes", path.nodes}, {"released_edges", edges}};
            });
            pass.capture.finish(*job.graph, std::span(job.wanted.nodes).subspan(job.old_size - 1),
                           pass.opposing, job.mission->robot_id);
            const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, job.planning_started,
                job.candidate.rank.wait_ms, job.candidate.step_attempt, job.plan.grant_block.sample());
            pass.pending.push_back({.candidate = &job.candidate, .route = std::move(route),
                .detour = std::move(path), .decision = decision,
                .grants_when_checked = pass.reservations.count(), .side_exit = true});
            return true;
        }
    }
    return false;
}

bool MissionRunner::GrantRoute::try_junction() {
    const auto unreleased = std::span(job.plan.routes[job.step]).subspan(job.old_size - 1);
    // Сосед подтвердил путь через Y. До X свободно ровно одно ребро.
    // Участок X → Y остаётся в horizon до следующей проверки.
    if (job.at_boundary && job.progress.waiting_for_release() && !entry_group &&
        !job.wait_for_step_confirmation && !job.mission->transit_yield && job.mission->yield_from.empty() &&
        allowed.free_nodes == job.old_size + 1 && !allowed.detour && !allowed.wait &&
        // При выезде со старта сохраняем порядок встречного проезда.
        (!job.stage_first_base || !runner.at_opposing_entry(pass.opposing, *job.mission, unreleased)) &&
        runner.ready_to_cross(*job.mission, job.plan, job.step, *job.graph, job.current)) {
        if (!pass.passages) pass.passages.emplace(runner.traffic_passages(pass.active));
        const auto& window = job.timed->grant_window;
        auto next = traffic::junction_approach(*job.graph, window, *pass.passages, pass.snapshot.occupants(), pass.reservations.held(),
            job.wanted, allowed, timing, [&](auto node) {
                return runner.stop_admitted(*job.mission, job.plan, job.step, node, false, false);
            });
        if (next) {
            pass.bids.push_back(traffic::junction_bid(window, job.mission->map_id,
                {std::span(next->nodes).last(2), std::span(next->edges).last(1), 0},
                job.candidate.rank, true));
            pass.capture.observe([&](json& f) { f["junction_approach"] = next->nodes.back(); });
            pass.capture.finish(*job.graph, std::span(job.wanted.nodes).subspan(job.old_size - 1),
                           pass.opposing, job.mission->robot_id);
            const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
                job.planning_started, job.candidate.rank.wait_ms, job.candidate.step_attempt, job.plan.grant_block.sample());
            pass.pending.push_back({.candidate = &job.candidate, .route = std::move(*next), .decision = decision,
                .before_conflict = 1, .grants_when_checked = pass.reservations.count(), .approach_to = job.wanted.nodes[job.old_size + 1]});
            return true;
        }
    }
    return false;
}

void MissionRunner::GrantRoute::record_reason() {
    if (allowed.reason.empty()) {
        runner.traffic_wait_reason_.erase(job.mission->id);
    } else {
        auto& last = runner.traffic_wait_reason_[job.mission->id];
        if (last != allowed.reason) {
            spdlog::info("[traffic] mission {}: {}", job.mission->id, allowed.reason);
            last = allowed.reason;
        }
    }
}

void MissionRunner::GrantRoute::enqueue_follower() {
    if (allowed.free_nodes > job.old_size && job.progress.released_nodes() == job.old_size &&
        job.progress.last_node_index() + 1 == job.old_size &&
        job.progress.waiting_for_release() && job.plan.status_instance == runner.mission_stream_instance_ &&
        pass.following.size() < traffic::PassReservations::limit) {
        const auto* robot = runner.live_traffic_state(job.mission->robot_id);
        if (robot && stopped_on_node(*robot, *job.graph, job.progress.last_node_id()) &&
            recovery_assessment::matches_move(*robot, job.mission->id, job.step, job.progress)) {
            const auto edges = following_on_wait();
            if (edges && edges <= allowed.free_nodes - job.old_size && job.old_size + edges < job.wanted.nodes.size()) {
                const auto released = job.old_size + edges;
                auto approach = job.wanted;
                approach.nodes.resize(released);
                approach.edges.resize(released - 1);
                const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
                    job.planning_started, job.candidate.rank.wait_ms, job.candidate.step_attempt,
                    job.plan.grant_block.sample());
                pass.following.push_back({&job.candidate, std::move(approach), job.old_size - 1,
                                     job.wanted.nodes[released], decision, checked, pass.reservations.count()});
                pass.capture.observe([&](json& f) {
                    f["following"] = {{"stop", job.graph->nodes[job.wanted.nodes[released - 1]].id},
                                      {"leader", allowed.blocking_robot}};
                });
            }
        }
    }
}

void MissionRunner::GrantRoute::record_wait() {
    pass.capture.finish(*job.graph, std::span(job.wanted.nodes).subspan(job.old_size - 1), pass.opposing, job.mission->robot_id);
    if (job.progress.waiting_for_release() && job.current.reached + 1 == job.old_size &&
        job.plan.status_instance == runner.mission_stream_instance_) {
        const auto owner = pass.inventory.find(allowed.blocking_robot);
        job.plan.base_wait.denied(allowed, *job.graph, job.wanted, owner == pass.inventory.end() ? nullptr : owner->second);
        if (owner != pass.inventory.end()) {
            job.plan.grant_block.denied(traffic::GrantClock::now());
            pass.blocked.push_back({job.candidate, *owner->second, job.wanted.nodes.back(), allowed.reason, job.at_boundary});
        }
    }
}
