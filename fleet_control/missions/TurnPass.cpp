#include "missions/TurnPass.hpp"
#include "missions/ExitReview.hpp"
#include "traffic/GrantTiming.hpp"

#include <spdlog/spdlog.h>

traffic::BaseResult MissionRunner::TurnPass::extend(const GrantCandidate& c, traffic::ProtectedRoute route,
        traffic::GrantDecision decision, const traffic::BaseLimits& limits) const {
    auto grant = traffic::BaseGrant::extend(c.mission->id, c.step, c.plan->progress[c.step], std::move(route));
    return apply(c, std::move(grant), decision, limits);
}

traffic::BaseResult MissionRunner::TurnPass::detour(const GrantCandidate& c, const Graph& graph,
        const traffic::ProtectedRoute& base, const routing::Route& route, std::size_t edges,
        traffic::GrantDecision decision, const traffic::GrantWindow::PassageEdges& shared,
        std::optional<traffic::MergeGuard> guard) const {
    auto grant = traffic::BaseGrant::detour(c.mission->id, c.step, c.plan->progress[c.step], graph, base, route, edges);
    if (!grant) return {};
    grant->merge_guard = std::move(guard);
    return apply(c, std::move(*grant), decision, {.shared = shared});
}

traffic::BaseResult MissionRunner::TurnPass::apply(const GrantCandidate& c, traffic::BaseGrant grant,
        traffic::GrantDecision decision, const traffic::BaseLimits& limits) const {
    auto& runner = check.runner;
    const auto issued = runner.queue_base(std::move(grant), decision, limits, &check.reservations);
    if (!issued) return {};

    // До расчёта следующей заявки учитываем принятую границу и ревизию, включая укорочение.
    const auto& job = *c.mission;
    previews.erase(job.map_id);
    runner.watch_extension(c, check.snapshot.base(job.robot_id), *issued, history);
    runner.detour_waits_.erase(job.id);
    if (issued->command.request().has_replace_tail()) passages.reset();
    return issued;
}

// И сохранённый порядок, и новая заявка проходят одну проверку на живых резервах.
traffic::GroupTurn::Next MissionRunner::review_turn(
    const TurnPass& pass, const std::string& id, traffic::GroupTurn& turn) {
    using Next = traffic::GroupTurn::Next;
    const auto& check = pass.check;
    const auto it = check.candidates.find(turn.route.robot);
    if (it == check.candidates.end() || it->second->mission->id != id) return Next::Replan;
    const auto& owner = *it->second;
    const auto& map = owner.mission->map_id;
    const auto* graph = maps_.find(map);
    const auto* planner = maps_.timed_detour(map);
    if (!graph || !planner) return Next::Replan;
    if (!pass.passages) pass.passages.emplace(traffic_passages(pass.active));
    const auto members = check.validate(owner, turn, *graph, *pass.passages);
    if (!members) return Next::Replan;

    const auto lead = traffic_routes_.find(turn.leader);
    const auto observed = lead == traffic_routes_.end() ? traffic::DetourObservation{} :
        detour_observation(*graph, lead->second, planner->forecast, check.now_ms);
    const auto submit = [&](const auto& route, const auto& shared) {
        const auto& first = *members->first;
        const auto decision = traffic::grant_decision(traffic::GrantKind::Extension,
            traffic::GrantClock::now(), first.rank.wait_ms, first.step_attempt, first.plan->grant_block.sample());
        const auto issued = pass.extend(first, route, decision, {.shared = shared});
        if (!issued) return false;
        record_turn(pass, turn, owner, first, *issued);
        spdlog::info("[traffic] group direct: {} to {} after {}", first.mission->id,
                     graph->nodes[issued->route.nodes.back()].id, turn.key);
        return true;
    };
    const auto branch = [&] { return try_turn_branch(pass, turn, owner, *graph, planner->grant_window); };
    const auto next = turn.advance(*graph, check.snapshot.occupants(), check.reservations.held(),
                                    observed, traffic::GrantClock::now(), submit, branch);
    if (next != Next::Hold) return next;

    traffic_wakeup_.watch(turn.leader, turn.until);
    for (const auto* p : members->waiting) {
        passage_order_.postpone(p->mission->id, traffic::PassageOrder::Wait::Group);
        p->plan->base_wait.note("queue", turn.leader);
        p->plan->grant_block.denied(traffic::GrantClock::now());
    }
    return next;
}

void MissionRunner::record_turn(const TurnPass& pass, const traffic::GroupTurn& turn,
                               const GrantCandidate& owner, const GrantCandidate& first,
                               const traffic::AppliedBase& issued) {
    using Exit = traffic::ExitConfirmation;
    const auto& winner = *first.mission;
    // Укороченная выдача не подтверждает согласованный выезд встречного.
    auto ack = Exit::opposing(turn, Exit::Clock::now(), owner.plan->progress[owner.step].revision(),
        issued.route, issued.command, first.step, first.step_attempt);
    if (!ack) return;
    traffic_wakeup_.watch(winner.robot_id, ack->until);
    pass.history.confirmations.insert_or_assign(owner.mission->id, std::move(*ack));
}

bool MissionRunner::try_turn_branch(const TurnPass& pass, const traffic::GroupTurn& turn, const GrantCandidate& c,
                                    const Graph& graph, const traffic::GrantWindow& window) {
    const auto& m = *c.mission;
    const auto options = pass.search.ready(m.id);
    if (!options) return false;
    const auto started = traffic::GrantClock::now();
    std::optional<traffic::TurnRoutes::Grant> grant;
    // Пока шёл поиск, другая заявка могла получить base. Проверяем путь заново.
    if (!pass.with_scene(graph, window, m.robot_id, [&](const auto& scene) {
        grant = options->routes.select(scene, options->paths, pass.entries);
        return grant.has_value();
    })) return false;
    const auto& path = options->paths.paths[grant->path];
    const auto decision = traffic::grant_decision(traffic::GrantKind::Detour, started,
        c.rank.wait_ms, c.step_attempt, c.plan->grant_block.sample());
    const auto issued = pass.detour(c, graph, traffic_routes_.at(m.robot_id), path, grant->count,
                                    decision, grant->shared);
    if (!issued) return false;
    spdlog::info("[traffic] group route: {} option {} to {} after {}", m.id,
                 grant->path + 1, graph.nodes[issued->route.nodes.back()].id, turn.key);
    return true;
}

bool MissionRunner::awaiting_exit(const traffic::ExitConfirmation& saved,
    const GrantCandidate& c, const traffic::ExitReview& review,
    const std::function<bool(std::uint32_t)>& can_wait,
    const std::function<bool(const traffic::ProtectedRoute&)>& clear_after) {
    using Result = traffic::ExitConfirmation::Result;
    traffic::ExitReview::Peer peer;
    const auto base = traffic_routes_.find(saved.robot);
    if (base != traffic_routes_.end()) peer.base = &base->second;
    peer.mission = missions_.find(saved.mission);
    const auto plan = plans_.find(saved.mission);
    peer.state = live_traffic_state(saved.robot);
    if (plan != plans_.end() && plan->second.status_instance == mission_stream_instance_ &&
        saved.step < plan->second.progress.size()) {
        peer.progress = &plan->second.progress[saved.step];
        peer.attempt = plan->second.boundary_position(saved.step).attempt;
    }
    const auto command = extensions_.find(saved.mission);
    if (command != extensions_.end()) peer.command = &command->second;
    const auto checked = review.check(saved, peer, can_wait, clear_after);
    const auto result = traffic::ExitReview::apply(saved, checked, peer.base, c.mission->id, detour_waits_);
    if (result == Result::Pending) {
        c.plan->base_wait.note("peer_state", saved.robot);
        traffic_wakeup_.watch(saved.robot, saved.until);
        c.plan->grant_block.denied(traffic::GrantClock::now());
        return true;
    }
    spdlog::info("[traffic] exit before detour: {} for {} revision {} {}",
        saved.mission, c.mission->id, saved.exit_revision,
        result == Result::Confirmed ? "confirmed" : result == Result::Expired ? "expired" : "replan");
    return false;
}
