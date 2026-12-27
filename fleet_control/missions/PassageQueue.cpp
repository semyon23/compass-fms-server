#include "missions/PassageQueue.hpp"
#include "missions/grants/ProposalReview.hpp"

#include "fleet/Availability.hpp"
#include "traffic/RollingRenewal.hpp"
#include "traffic/StepIntent.hpp"

#include <spdlog/spdlog.h>

namespace queue = traffic::grant_queue;

std::optional<traffic::MoveRevision> MissionRunner::TurnPass::revision_of(const GrantCandidate& c) const {
    const auto move = check.runner.observe_move(c, check.now_ms);
    if (!move || c.step_attempt != 1) return {};
    return move->revision(check.runner.mission_stream_epoch_, check.reservations.count());
}

bool MissionRunner::TurnPass::follow_stop(const GrantCandidate& candidate, const Graph& graph,
                                          std::uint32_t from, std::uint32_t at, std::uint32_t to) const {
    // Одинаковая проверка при выборе точки и перед выдачей после чужого резерва.
    if (!passages) passages.emplace(check.runner.traffic_passages(active));
    const auto& mission = *candidate.mission;
    const auto& before = graph.nodes[from].id;
    const auto& node = graph.nodes[at].id;
    const auto& after = graph.nodes[to].id;
    return passages->can_wait_following(graph.map_id, node, mission.robot_id, {before, after}) &&
        !opposing_lane(check.opposing, graph.map_id, before, node, mission.robot_id).shared &&
        !opposing_lane(check.opposing, graph.map_id, node, after, mission.robot_id).shared &&
        check.runner.stop_admitted(mission, *candidate.plan, candidate.step, at, false, false);
}

void MissionRunner::PassageQueue::run(std::span<FollowingGrant> following) {
    // Порядок выбираем один раз. После каждой выдачи проверяем оставшиеся заявки.
    const auto order = ranking.choose();
    ProposalReview::queue(ranking, order, following);
    index_intents();
    queue::serve(order, following.size(),
        [&] { return ranking.reservations.full(); },
        [&](auto i) { try_ranked(i); },
        [&](auto i) { try_following(following.subspan(i)); });
}

bool MissionRunner::PassageQueue::can_wait(const Mission& mission, const Graph& graph,
                                           std::uint32_t node) const {
    if (!pass.passages) pass.passages.emplace(runner.traffic_passages(pass.active));
    return pass.passages->can_wait(graph.map_id, graph.nodes[node].id, mission.robot_id);
}

void MissionRunner::PassageQueue::index_intents() {
    for (const auto& bid : ranking.bids)
        for (const auto& visit : bid.junctions) ++intents[{bid.map, visit.node}].bids;
    if (intents.empty()) return;
    for (auto* mission : pass.active) add_intent(*mission);
}

void MissionRunner::PassageQueue::add_intent(Mission& mission) {
    if ((mission.state != "RUNNING" && mission.state != "ASSIGNED") || runner.is_next(mission.id) ||
        mission.transit_yield || !mission.yield_from.empty() || runner.extensions_.contains(mission.id) ||
        pass.history.confirmations.contains(mission.id) || runner.passage_order_.postponed(mission.id)) return;
    const auto& plan = runner.plans_.at(mission.id);
    const auto s = static_cast<std::size_t>(mission.current_step.value_or(0));
    const auto& base = runner.traffic_routes_.at(mission.robot_id);
    if (s >= plan.progress.size() || s >= mission.steps.size()) return;
    const auto& state = plan.progress[s];
    const bool at_goal = reaches_step_end(plan, s, base);
    const auto next = at_goal ? s + 1 : s;
    if (!next || next >= plan.routes.size() || next >= plan.edges.size() ||
        !mission.steps[next - 1].actions.empty() ||
        plan.routes[next].size() < 3 || (!at_goal && !base.edges.empty()) ||
        state.revision() != state.confirmed_revision() || !state.update_rejected().empty() ||
        state.released_nodes() != base.nodes.size() || state.last_node_index() != base.reached ||
        (plan.status_instance != runner.mission_stream_instance_ &&
         !(mission.state == "ASSIGNED" && plan.status_instance.empty() && base.edges.empty()))) return;
    const auto* graph = runner.maps_.find(mission.map_id);
    const auto* planner = runner.maps_.timed_detour(mission.map_id);
    if (!graph || !planner || plan.traffic_version != graph->version) return;
    const auto entry = graph->find_node(plan.routes[next][1]);
    if (!entry || (!at_goal && runner.confirmed_boundary(mission, plan, s, *graph))) return;
    const auto pos = intents.find({mission.map_id, *entry});
    if (pos == intents.end() || pos->second.bids != 1 || !ranking.snapshot.healthy(mission.robot_id)) return;
    const auto eta = arrival(mission, plan, next, *graph, *planner);
    if (!eta) return;
    // При двух прогнозах сохраняем обычный порядок выдачи.
    if (pos->second.owner) ++pos->second.bids;
    else pos->second = {1, &mission, next, *eta};
}

std::optional<traffic::Time> MissionRunner::PassageQueue::arrival(
    const Mission& mission, const Plan& plan, std::size_t next, const Graph& graph,
    const traffic::TimedDetourPlanner& planner) const {
    const auto& base = runner.traffic_routes_.at(mission.robot_id);
    // В начале шага достаточно подтверждённой позиции. На ходу нужен State этого заказа.
    if (base.reached == base.edges.size()) {
        const auto* r = runner.live_traffic_state(mission.robot_id);
        if (!r || (!r->mission_id().empty() && r->mission_id() != mission.id) ||
            !stopped_on_node(*r, graph, plan.routes[next].front())) return {};
        return 0;
    }
    const auto motion = runner.detour_observation(graph, base, planner.forecast, pass.check.now_ms);
    if (!motion.progress || motion.confirmed_exit_edges != base.edges.size() - base.reached) return {};
    const auto eta = planner.grant_window.remaining_time(std::span(base.edges).subspan(base.reached), *motion.progress);
    if (eta > traffic::GrantWindow::renew_before) return {};
    return eta;
}

bool MissionRunner::PassageQueue::wait_for_step(std::size_t i, const Graph& graph) const {
    const auto& proposal = ranking.pending[i];
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    const auto& route = proposal.route;
    const auto entry = route.nodes[route.reached + 1];
    const auto intent = intents.find({mission.map_id, entry});
    if (intent == intents.end() || intent->second.bids != 1 || !intent->second.owner ||
        !ranking.plain_exit(i) || !can_wait(mission, graph, route.nodes[route.reached])) return false;
    const auto& [visits, peer, step, eta] = intent->second;
    auto& plan = runner.plans_.at(peer->id);
    const auto& window = runner.maps_.timed_detour(mission.map_id)->grant_window;
    if (runner.extensions_.contains(peer->id) || peer->priority != mission.priority ||
        candidate.rank.score != mission.priority) return false;

    const auto loss = traffic::preview_step(graph, window, ranking.snapshot.occupants(), ranking.reservations.held(),
        route, runner.traffic_routes_.at(peer->robot_id), eta, plan.routes[step], plan.edges[step],
        [&](auto node, bool final) {
            return pass.passages->can_wait(mission.map_id, graph.nodes[node].id, peer->robot_id) &&
                runner.stop_admitted(*peer, plan, step, node, final, false);
        });
    if (!loss) return false;
    spdlog::info("[traffic] step order {} vs {} at {}: wait {} / {} ms, approach {} ms",
        mission.id, peer->id, graph.nodes[entry].id, loss->ready_first, loss->peer_first, eta);
    // Даём соседу время подтвердить шаг. Прогноз не разрешает ему въезд.
    const auto until = candidate.plan->grant_wait.review_step(tick, std::chrono::milliseconds(loss->review_ms()));
    if (!until || *until <= traffic::GrantClock::now() ||
        !runner.stop_admitted(mission, *candidate.plan, candidate.step, route.nodes[route.reached], false, false))
        return false;
    candidate.plan->base_wait.note("peer_state", peer->robot_id, graph.nodes[entry].id);
    runner.traffic_wakeup_.watch(peer->robot_id, *until);
    return true;
}

bool MissionRunner::PassageQueue::wait_at_fork(const PendingGrant& proposal, const Graph& graph) const {
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    const auto& base = runner.traffic_routes_.at(mission.robot_id);
    auto& review = candidate.plan->fork_review;
    const auto changes = ranking.reservations.changes_since(proposal.grants_when_checked);
    if (!proposal.direct || proposal.group_first || !proposal.approach_after.empty() ||
        !mission.yield_from.empty() || (changes.empty() && !review)) return false;
    const auto stopped = [&](const auto& peer) { return runner.fork_peer(graph, peer, pass.check.now_ms); };
    const auto safe = [&](auto node) {
        return can_wait(mission, graph, node) &&
            runner.stop_admitted(mission, *candidate.plan, candidate.step, node, false, false);
    };
    const auto& window = runner.maps_.timed_detour(mission.map_id)->grant_window;
    const auto clock = traffic::GrantClock::now();
    const bool pending = review && review->route == base.key && review->reached == base.reached;
    const auto* peer = traffic::wait_at_fork(window, base, *proposal.direct, *proposal.detour,
        proposal.route.nodes.size() - base.nodes.size(), ranking.reservations.held(), changes, clock,
        candidate.rank.wait_ms, review, stopped, safe);
    if (!peer) return false;
    candidate.plan->base_wait.note("peer_state", peer->robot);
    runner.traffic_wakeup_.watch(peer->robot, review->until);
    candidate.plan->grant_block.denied(clock);
    if (!pending)
        spdlog::info("[traffic] fork: {} waits at {} for {} after reservation by {}, budget {} ms",
            mission.id, graph.nodes[base.nodes.back()].id, peer->robot, review->leader,
            std::chrono::ceil<std::chrono::milliseconds>(review->until - clock).count());
    return true;
}

bool MissionRunner::PassageQueue::current(const PendingGrant& proposal, const Graph& graph, bool changed) const {
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    if (runner.extensions_.contains(mission.id) || pass.history.confirmations.contains(mission.id) ||
        runner.passage_order_.postponed(mission.id)) return false;
    const auto branches = runner.passage_order_.view();
    if (proposal.review && (proposal.review != pass.revision_of(candidate) ||
        !branches.allows(mission, candidate.step, proposal.route, candidate.plan->service_turn) ||
        (proposal.detour && !runner.at_tail_boundary(mission, *candidate.plan, candidate.step, graph)))) {
        candidate.plan->base_wait.note("recheck");
        return false;
    }
    if (proposal.branch_change && branches.in_group(proposal.route)) {
        candidate.plan->base_wait.note("recheck");
        return false;
    }
    if (mission.transit_yield && runner.traffic_routes_.at(mission.robot_id).edges.empty() &&
        (changed || !runner.transit_yield_current(mission))) return false;
    return true;
}

bool MissionRunner::PassageQueue::clear(std::size_t i, const Graph& graph, queue::Check check) const {
    if (check == queue::Check::Current) return true;
    const auto& proposal = ranking.pending[i];
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    const auto& route = proposal.route;
    const auto& occupants = ranking.snapshot.occupants();
    const auto& held = ranking.reservations.held();
    if (check == queue::Check::Approach) {
        // Учитываем и лидера, и все выдачи между его резервом и этим подъездом.
        const auto& base = runner.traffic_routes_.at(mission.robot_id);
        const bool ok = runner.traffic_gate_.detour_approach_clear(graph, occupants, held, base,
            *proposal.detour, route.nodes.size() - base.nodes.size(),
            [&](auto node) { return can_wait(mission, graph, node); });
        runner.pass_trace_.approach(mission.id, proposal.approach_after, held, ok);
        return ok;
    }
    if (check != queue::Check::Route) return false;
    const auto stop = route.nodes.back();
    const auto refused = [&](const traffic::RenewalCheck& result) {
        // На ходу резерв мог измениться между выбором границы и очередью выдачи.
        if (!proposal.following_approach_exit || !runner.pass_trace_.selected(mission.id)) return;
        const auto& base = runner.traffic_routes_.at(mission.robot_id);
        if (base.reached == base.edges.size()) return;
        runner.pass_trace_.renewal(mission.id, base, candidate.plan->progress[candidate.step].revision(),
            graph.nodes[base.nodes.back()].id, graph.nodes[stop].id, result);
    };
    const auto free = [&](const auto& path) {
        const auto result = runner.traffic_gate_.check(graph, occupants, held, path);
        if (!result.granted) refused({traffic::RenewalCheck::Action::Hold, "recheck_route", {},
                                     result.blocking_robot, result.reason});
        return result.granted;
    };
    const auto safe = [&](auto next) {
        const bool ok = pass.follow_stop(candidate, graph, route.nodes[route.nodes.size() - 2], stop, next);
        if (!ok) refused({traffic::RenewalCheck::Action::Hold, "recheck_stop", graph.nodes[stop].id});
        return ok;
    };
    if (const auto exit = proposal.following_approach_exit) {
        if (!queue::exit_clear(graph, route, *exit, free, safe)) return false;
    } else if (!free(route)) return false;
    if (ranking.bids[i].junctions.empty() || !proposal.after_stop || can_wait(mission, graph, stop)) return true;
    return !proposal.detour && safe(*proposal.after_stop);
}

traffic::BaseResult MissionRunner::PassageQueue::submit(std::size_t i, const Graph& graph) const {
    auto& proposal = ranking.pending[i];
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    if (proposal.detour) {
        if (wait_at_fork(proposal, graph)) return {};
        const auto& base = runner.traffic_routes_.at(mission.robot_id);
        return pass.detour(candidate, graph, base, *proposal.detour,
            proposal.route.nodes.size() - base.nodes.size(), proposal.decision,
            proposal.selected_exit ? proposal.shared : traffic::GrantWindow::PassageEdges{});
    }
    const bool allow_shorter = !proposal.group_first && !proposal.clears_for &&
        proposal.approach_after.empty() && proposal.shared.none() && !proposal.before_conflict &&
        !proposal.rolling_junction && !proposal.checked_exit_after_lookahead &&
        !proposal.following_approach_exit && !proposal.common_approach &&
        !mission.transit_yield && mission.yield_from.empty();
    if (allow_shorter && wait_for_step(i, graph)) return {};
    return pass.extend(candidate, std::move(proposal.route), proposal.decision, {
        .shared = proposal.shared, .before_conflict = proposal.before_conflict,
        .rolling_junction = proposal.rolling_junction,
        .checked_exit_after_lookahead = proposal.checked_exit_after_lookahead,
        .allow_shorter = allow_shorter && !proposal.linked_first,
        .approach_to = proposal.approach_to});
}

void MissionRunner::PassageQueue::try_ranked(std::size_t i) const {
    auto& proposal = ranking.pending[i];
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    const auto& work = ranking.reservations;
    runner.pass_trace_.ranked(mission.id, proposal.route, proposal.approach_after,
                              proposal.grants_when_checked, work.count());
    const bool changed = !work.changes_since(proposal.grants_when_checked).empty();
    if (changed) candidate.plan->base_wait.note("recheck");
    if (proposal.review_after && ranking.pending[*proposal.review_after].reserved) {
        spdlog::info("[traffic] mission {}: recheck detour after extension of {}", mission.id,
                     ranking.pending[*proposal.review_after].candidate->mission->id);
        return;
    }
    const auto* graph = runner.maps_.find(mission.map_id);
    const queue::Review review{
        .order_sensitive = proposal.shared.any() || proposal.before_conflict ||
                           proposal.rolling_junction || proposal.side_exit,
        .linked_first = proposal.linked_first,
        .linked_approach = proposal.linked_approach,
        .dependent = !proposal.approach_after.empty()};
    const auto check = review.select(changed, ranking.linked, work.changes_since(ranking.linked_at), proposal.route);
    if (check == queue::Check::Replan || !current(proposal, *graph, changed) || !clear(i, *graph, check)) return;

    const auto proposed = proposal.route.nodes.size();
    const auto issued = submit(i, *graph);
    if (!issued) return;
    proposal.reserved = true;
    remember(proposal, *graph, *issued);
    report(i, *graph, issued->route, proposed);
}

void MissionRunner::PassageQueue::remember(PendingGrant& proposal, const Graph& graph,
                                            const traffic::AppliedBase& issued) const {
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    const auto& request = issued.command.request();
    const auto& exit = issued.route;
    const auto stop = exit.nodes.back();
    const auto added = exit.edges.size() - exit.reached;
    // Только принятая base переносит ожидание на следующую границу.
    if (proposal.queue_arrival && !proposal.detour) {
        auto& plan = *candidate.plan;
        plan.queue_wait = std::move(*proposal.queue_arrival).accept(exit, request.revision(), plan.following_review);
    }
    if (proposal.linked_first)
        spdlog::info("[traffic] linked order: {} reserved to {} before {}", mission.id,
                     graph.nodes[stop].id, ranking.linked.at(mission.robot_id).peer);
    if (proposal.linked_approach)
        spdlog::info("[traffic] linked approach: {} reserved to {}", mission.id, graph.nodes[stop].id);
    if (proposal.selected_exit && !proposal.departure_order)
        spdlog::info("[traffic] joint exit: {} via {} ({} edges)", mission.id,
                     graph.nodes[stop].id, added);
    if (proposal.departure_order) {
        const auto* saved = runner.passage_order_.issued(std::move(*proposal.departure_order),
            exit, request.revision());
        if (saved && proposal.detour)
            spdlog::info("[traffic] group exit: {} via {} ({} edges)", mission.id,
                         graph.nodes[stop].id, saved->sequence.front().edges.size());
    }
    // Храним ревизию установленной команды. Сосед ждёт подтверждения выезда.
    if (const auto* waiting = proposal.clears_for) {
        const auto& a = *waiting->mission;
        pass.history.confirmations.insert_or_assign(a.id, traffic::ExitConfirmation{
            runner.traffic_routes_.at(a.robot_id).key, exit.key, mission.id, mission.robot_id,
            waiting->plan->progress[waiting->step].revision(), request.revision(),
            candidate.step_attempt, exit.version, candidate.step, request.released_nodes(),
            runner.mission_stream_epoch_, proposal.until});
        runner.detour_waits_.erase(a.id);
        runner.traffic_wakeup_.watch(mission.robot_id, proposal.until);
        spdlog::info("[traffic] exit before detour: {} reserved to {} for {} revision {}",
                     mission.id, graph.nodes[stop].id, a.id, request.revision());
    }
}

void MissionRunner::PassageQueue::report(std::size_t i, const Graph& graph,
                                          const traffic::ProtectedRoute& accepted, std::size_t proposed) const {
    const auto stop = accepted.nodes.back();
    const auto& proposal = ranking.pending[i];
    const auto& candidate = *proposal.candidate;
    const auto& mission = *candidate.mission;
    const auto& junctions = ranking.bids[i].junctions;
    if (proposal.common_approach)
        spdlog::info("[traffic] common approach: {} extends to {} without replacing the tail",
                     mission.id, graph.nodes[stop].id);
    else if (proposal.side_exit)
        spdlog::info("[traffic] mission {}: side exit to {} while the goal is occupied",
                     mission.id, graph.nodes[stop].id);
    else if (proposal.group_first)
        spdlog::info("[traffic] opposing group: {} goes first to {}", mission.id, graph.nodes[stop].id);
    else if (!proposal.approach_after.empty())
        spdlog::info("[traffic] opposing group: {} approaches to {} after reserving the passage for {}",
            mission.id, graph.nodes[stop].id,
            proposal.approach_after);
    else if (proposal.shared.any())
        spdlog::info("[traffic] passage: {} clears to {}", mission.id, graph.nodes[stop].id);
    else if (proposal.rolling_junction)
        spdlog::info("[traffic] rolling junction: {} extends to {}", mission.id, graph.nodes[stop].id);
    if (!junctions.empty() && accepted.nodes.size() == proposed) {
        const auto& first = junctions.front();
        spdlog::info("[traffic] junction {}: {} released to {} for mission {} (entry {} ms, crossing {} ms)",
                     graph.nodes[first.node].id, mission.robot_id, graph.nodes[stop].id, mission.id,
                     first.entry, ranking.bids[i].stop_at - first.entry);
    }
    spdlog::info("[traffic] mission {}: reserved {} nodes for {} (score {}, wait {} ms)",
        mission.id, accepted.nodes.size(), proposal.detour ? "detour" : "extension",
        candidate.rank.score, candidate.rank.wait_ms);
}

queue::Follower MissionRunner::PassageQueue::FollowingGrant::bid() const {
    return {route.map, {std::span(route.nodes).subspan(anchor),
                        std::span(route.edges).subspan(anchor), 0}, candidate->rank};
}

void MissionRunner::PassageQueue::try_following(std::span<FollowingGrant> remaining) const {
    const auto* graph = runner.maps_.find(remaining.front().route.map);
    const auto& window = runner.maps_.timed_detour(graph->map_id)->grant_window;
    const auto first = queue::first_follower(window, remaining.size(), [&](auto j) { return remaining[j].bid(); });
    if (first) std::swap(remaining.front(), remaining[first]);

    auto& grant = remaining.front();
    const auto& candidate = *grant.candidate;
    const auto& mission = *candidate.mission;
    if (grant.review && (grant.review != pass.revision_of(candidate) ||
        !runner.passage_order_.view().allows(mission, candidate.step, grant.route, candidate.plan->service_turn))) return;
    if (runner.extensions_.contains(mission.id) || runner.passage_order_.postponed(mission.id)) return;

    // Пока шла общая очередь, другой робот мог закрыть место ожидания.
    const auto stop = grant.route.nodes.back();
    if (!pass.follow_stop(candidate, *graph, grant.route.nodes[grant.route.nodes.size() - 2], stop,
                          grant.after_stop)) return;
    if (!runner.traffic_gate_.check(*graph, ranking.snapshot.occupants(), ranking.reservations.held(),
                                    grant.route).granted) return;
    const auto issued = pass.extend(candidate, std::move(grant.route), grant.decision);
    if (!issued) return;
    spdlog::info("[traffic] mission {}: following approach to {}", mission.id, graph->nodes[issued->route.nodes.back()].id);
}
