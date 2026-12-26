#include "missions/GrantRequest.hpp"
#include "missions/GrantRoute.hpp"
#include "missions/WorkPoint.hpp"
#include "missions/ExitReview.hpp"
#include "traffic/ClearBeforeDetour.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/TransitYield.hpp"
#include <algorithm>
#include <format>

using nlohmann::json;

void MissionRunner::TrafficRound::plan(std::size_t candidate_index) {
    const auto& candidate = ordered[candidate_index];
    auto* mission = candidate.mission;
    if (runner.passage_order_.postponed(mission->id)) return;
    if (runner.extensions_.contains(mission->id)) return;

    candidate.plan->base_wait.note("unresolved");
    const auto planning_started = traffic::GrantClock::now();
    const auto* graph = runner.maps_.find(mission->map_id);
    const auto* timed = runner.maps_.timed_detour(mission->map_id);
    if (!graph || !timed) return;

    const auto& current = runner.traffic_routes_.at(mission->robot_id);
    traffic::Time remaining = 0;
    bool needs_uncontested_path = false;
    if (current.reached < current.edges.size()) {
        const auto move = runner.observe_move(candidate, now);
        if (!move) return;
        const auto renewal = move->renewal(*timed);
        if (!renewal) return;
        remaining = renewal->remaining;
        needs_uncontested_path = renewal->uncontested;
    }
    GrantRequest request{*this, candidate_index, *graph, *timed, planning_started,
                         current, remaining, needs_uncontested_path};
    request.run();
}

const traffic::LinkedTurn* MissionRunner::GrantRequest::linked_turn() const {
    const auto advice = pass.linked.find(mission->robot_id);
    return pass.reservations.count() == pass.linked_at && advice != pass.linked.end() &&
        advice->second.fits(wanted) ? &advice->second : nullptr;
}

void MissionRunner::GrantRequest::run() {
    if (mission->transit_yield && stage_first_base) {
        submit_transit();
        return;
    }

    // Для обычной выдачи достаточно принятого State на старте шага.
    allow_following_approach = stage_first_base &&
        (at_boundary || runner.confirmed_boundary(*mission, plan, step, *graph));
    recheck_departure = step == 0 && stage_first_base && candidate.step_attempt == 1 &&
        !actions.empty() && can_replan_actions(actions);
    // Сначала обычный state с подтверждением order в стартовой точке.
    if (recheck_departure && !at_boundary) return;
    // Только у выезда после первого шага на месте есть временная точка.
    local_departure = step == 1 && plan.routes.front().size() == 1 &&
        work_point::move_only(*mission);
    begin_capture();
    // Пока подтверждается новый заказ, частичный подъезд может увести за развилку.
    // Ждём только там, где после подтверждения сможем проверить замену хвоста.
    wait_for_step_confirmation =
        step > 0 && progress.released_nodes() == 1 && !at_boundary &&
        can_replan_actions(actions) &&
        step < plan.step_attempts.size() && plan.step_attempts[step] == 1;
    decision_tick = std::chrono::steady_clock::now();
    if (waiting_for_exit()) return;

    GrantRoute review{*this};
    review.run();
}

void MissionRunner::GrantRequest::submit_transit() {
    if (!runner.transit_yield_current(*mission)) {
        runner.cancel_transit(mission->id);
        return;
    }
    if (!at_boundary || !runner.ready_to_cross(*mission, plan, step, *graph, current)) return;
    const auto grant = traffic::transit_departure_grant(*graph, timed->grant_window,
        pass.snapshot.occupants(), pass.reservations.held(), wanted);
    if (!grant.granted || !runner.stop_admitted(*mission, plan, step, wanted.nodes.back(), true)) return;

    // Ставим проезд до стоянки в обычную очередь перекрёстков.
    // Ожидающий робот получит продолжение по принятому State.
    pass.bids.push_back(traffic::junction_bid(timed->grant_window, mission->map_id,
        {wanted.nodes, wanted.edges, remaining}, candidate.rank, true));
    const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
        planning_started, candidate.rank.wait_ms, candidate.step_attempt, plan.grant_block.sample());
    pass.pending.push_back({&candidate, std::move(wanted), {}, decision,
        false, {}, {}, 0, false, {}, {}, pass.reservations.count()});
}

void MissionRunner::GrantRequest::begin_capture() const {
    pass.capture.begin(mission->id, *graph, runner.maps_.default_speed(), [&](json& f) {
        f = {{"mission", mission->id}, {"step", step}, {"attempt", candidate.step_attempt},
             {"revision", progress.revision()}, {"at_ms", pass.now}, {"remaining", remaining},
             {"rank", candidate.rank.score}, {"wait_ms", candidate.rank.wait_ms},
             {"passed_robots", plan.grant_wait.credit(mission->priority).passed},
             {"base_request", progress.base_requested()},
             {"allow_following_approach", allow_following_approach}, {"wanted", wanted}, {"held", pass.reservations.held()},
             {"occupants", pass.snapshot.occupants()}, {"can_wait", json::object()}, {"observations", json::object()}};
        if (at_boundary) f["following_chain"] = following();
        // Отмечаем возврат только в кадре диагностики. Выданная base не меняется.
        if (const auto via = traffic::replay::confirmed_return_via(current))
            f["confirmed_return_via"] = graph->nodes.at(*via).id;
        if (turn)
            f["linked_turn"] = {{"peer", turn->peer}, {"entry", graph->nodes[turn->entry].id},
                {"choice", turn->approach ? "approach" : turn->moves() ? "first" : "yield"},
                {"limit", graph->nodes[turn->limit.nodes.back()].id}};
    });
}

const std::vector<traffic::FollowingQueue::Link>& MissionRunner::GrantRequest::following() const {
    if (following_) return *following_;
    // Робот с полностью выданным шагом может удерживать выезд.
    // Читаем его State и прогресс, даже если он не просит продление.
    const auto read = [&](const traffic::TrafficOccupant& owner, const traffic::ProtectedRoute* base) {
        const auto* state = runner.live_traffic_state(owner.robot);
        traffic::FollowingQueue::Peer peer{state};
        if (!state || !base) return peer;
        const auto* job = runner.missions_.find(state->mission_id());
        if (!job || job->state != "RUNNING" || job->robot_id != owner.robot ||
            job->map_id != graph->map_id || !job->current_step || *job->current_step < 0) return peer;
        const auto i = static_cast<std::size_t>(*job->current_step);
        const auto it = runner.plans_.find(job->id);
        if (it == runner.plans_.end() ||
            base->key != std::format("{}/{}/s{}", job->id, runner.journal_attempt(job->id), i)) return peer;
        const auto& p = it->second;
        if (p.traffic_version != graph->version || i >= p.progress.size() || i >= p.step_attempts.size())
            return peer;

        const auto cmd = runner.extensions_.find(job->id);
        if (cmd != runner.extensions_.end()) peer.extension = &cmd->second;
        peer.step.emplace(traffic::TrafficChanges::Step{p.status_instance, job->robot_id, job->id,
            i, p.step_attempts[i], p.progress[i], peer.extension != nullptr});
        if (p.progress[i].waiting_for_release() && !peer.step->sending) {
            const auto entry = std::ranges::find_if(pass.ordered, [&](const auto& c) {
                return c.mission == job && c.step == i;
            });
            if (entry != pass.ordered.end()) peer.plan = requested_path(*graph, *entry, *base);
        }
        return peer;
    };
    const traffic::FollowingQueue queue{*graph, pass.snapshot.occupants(), pass.reservations.held(),
                                         runner.mission_stream_instance_, pass.now, read};
    return following_.emplace(queue.inspect(wanted));
}

bool MissionRunner::GrantRequest::stop_available(std::uint32_t node) const {
    if (!pass.passages) pass.passages.emplace(runner.traffic_passages(pass.active));
    const bool ok = pass.passages->can_wait(mission->map_id, graph->nodes[node].id, mission->robot_id);
    pass.capture.observe([&](json& f) { f["can_wait"][std::to_string(node)] = ok; });
    return ok;
}

bool MissionRunner::GrantRequest::waiting_for_exit() {
    if (auto it = pass.history.confirmations.find(mission->id); it != pass.history.confirmations.end()) {
        const traffic::ExitReview review{current, graph->map_id, progress.revision(),
            at_boundary, runner.mission_stream_epoch_, pass.now, decision_tick};
        const auto clear_after = [&](const auto& peer) {
            return traffic::clear_after_exit(*graph, pass.snapshot.occupants(), pass.reservations.held(), wanted, peer);
        };
        // Ответ на команду разрешает только повторную проверку пути.
        if (runner.awaiting_exit(it->second, candidate, review, can_wait, clear_after)) return true;
        pass.history.confirmations.erase(it);
    }
    return false;
}

traffic::DetourTiming MissionRunner::GrantRequest::forecast() const {
    const auto waiting = runner.detour_waits_.find(mission->id);
    // Для продления на ходу также можем подтвердить выезд соседа по его base.
    return {
        *timed,
        [this](const traffic::ProtectedRoute& peer) {
            const auto& review = plan.detour_review;
            const auto o = runner.detour_observation(*graph, peer, timed->forecast, pass.now,
                traffic::DetourTiming::limits.max_sample_age,
                review && decision_tick < review->until ? &*review : nullptr);
            pass.capture.observe([&](json& f) { f["observations"][peer.robot] = traffic::replay::observation(o); });
            return o;
        },
        decision_tick,
        waiting == runner.detour_waits_.end() ? nullptr : &waiting->second,
        [this](std::span<const std::uint32_t> path) {
            const bool queued = runner.has_ready_opposing(*graph, *mission, pass.opposing, path, pass.now);
            pass.capture.observe([&](json& f) {
                f["ready_opposing"].push_back({{"path", std::vector(path.begin(), path.end())},
                                               {"queued", queued}});
            });
            return queued;
        },
        at_boundary && !pass.prepared.transit_moves.empty()
            ? runner.transit_clearance(candidate, *graph, current, pass.prepared.transit_moves, now_ms(), decision_tick)
            : std::nullopt,
        [this] { return opposing_queue(); }};
}

std::optional<traffic::OpposingQueue> MissionRunner::GrantRequest::opposing_queue() const {
    // Сверяем встречные заявки в том числе между сообщениями State.
    const auto stop = current.nodes.back();
    if (!can_wait(stop) || !runner.stop_admitted(*mission, plan, step, stop, false, false)) return {};
    std::vector<traffic::ReadyPassage> peers;
    runner.has_ready_opposing(*graph, *mission, pass.opposing,
        std::span(wanted.nodes).subspan(current.reached), pass.now, &peers);
    pass.capture.observe([&](json& f) {
        // [] — проверили остановку, все встречные уже получили base.
        f["queue_paths"] = json::array();
        for (const auto& peer : peers) f["queue_paths"].push_back(peer.path);
    });
    return traffic::opposing_clearance(timed->grant_window, wanted, peers);
}

bool MissionRunner::GrantRequest::same_direction(std::span<const std::uint32_t> path, std::size_t i) const {
    if (!i || i + 1 >= path.size()) return false;
    const bool ok = pass.turn_pass.follow_stop(candidate, *graph, path[i - 1], path[i], path[i + 1]);
    pass.capture.observe([&](json& f) {
        f["following_stops"][std::format("{}/{}/{}", path[i - 1], path[i], path[i + 1])] = ok;
    });
    return ok;
}
