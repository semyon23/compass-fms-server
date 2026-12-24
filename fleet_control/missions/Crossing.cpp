#include "missions/FirstGrant.hpp"
#include "fleet/Availability.hpp"

#include <spdlog/spdlog.h>

namespace passage = traffic::passage;

// Для трёх и более заявок на узел единственного соседа нет.
// При слиянии учитываем только готовый попутный выезд на то же ребро.
const MissionRunner::GrantCandidate* MissionRunner::crossing_peer(
    const Crossing& scan, std::size_t junction, bool following_merge) const {
    const auto& graph = scan.request.graph;
    const auto& path = scan.approach.path;
    const auto& node = graph.nodes[path[junction]].id;
    const auto ordered = scan.request.pass.check.ordered;
    const auto waiting = [&](std::size_t i) {
        const auto& other = ordered[i];
        if (extensions_.contains(other.mission->id)) return false;
        if (!following_merge) return true;
        const auto released = static_cast<std::size_t>(other.plan->progress[other.step].released_nodes());
        const auto& route = other.plan->routes[other.step];
        return released + 1 < route.size() && route[released] == node &&
            route[released + 1] == graph.nodes[path[junction + 1]].id &&
            at_tail_boundary(*other.mission, *other.plan, other.step, graph);
    };
    const auto index = scan.requests.intersections.sole_peer(graph.map_id, node, scan.self, waiting);
    return index ? &ordered[*index] : nullptr;
}

std::optional<MissionRunner::Yield> MissionRunner::check_crossings(const Crossing& scan) {
    const auto& request = scan.request;
    const auto& robot = request.candidate.mission->robot_id;
    const auto* state = live_traffic_state(robot);
    if (!scan.at_boundary && (!state || state->paused() ||
        state->safety().emergency_stop() != fms::v1::EMERGENCY_STOP_NONE ||
        state->safety().field_violation() ||
        !stopped_on_node(*state, request.graph, request.graph.nodes[request.current.nodes.back()].id)))
        return {};

    for (std::size_t i = 1; i <= scan.route.edges.size(); ++i) {
        if (auto result = try_crossing(scan, i)) return result;
    }
    return {};
}

std::optional<MissionRunner::Yield> MissionRunner::try_crossing(const Crossing& scan, std::size_t index) {
    const auto& request = scan.request;
    const auto& pass = request.pass;
    const auto& graph = request.graph;
    const auto& candidate = request.candidate;
    const auto& path = scan.approach.path;
    const auto& node = graph.nodes[path[index]].id;
    // Учитываем ребро сразу за окном проверки, если путь там продолжается.
    const auto against = index + 1 < path.size() ? opposing_lane(pass.check.opposing, graph.map_id,
        node, graph.nodes[path[index + 1]].id, candidate.mission->robot_id) : OpposingLane{};
    const bool reverse = against.shared || scan.approach.opposing(index - 1);
    const bool merge = reverse ? scan.in_group : scan.at_entry;
    if (merge && (!scan.at_boundary || scan.detour || index <= 1 ||
        index >= scan.route.edges.size() || !scan.approach.window.is_junction(path[index]))) return {};
    const auto* peer = merge || !reverse ? crossing_peer(scan, index, merge) : against.peer;
    if (!peer || peer->rank.score < candidate.rank.score) return {};
    if (!reverse && !scan.linked_peer.empty() && scan.linked_peer == peer->mission->robot_id &&
        peer->mission->current_step == static_cast<int>(peer->step)) return {};
    if (scan.distant && peer->mission == scan.distant->mission && peer->step == scan.distant->step) return {};

    const auto stop = scan.approach.stop_before(index, merge);
    if (!stop) return {};
    if (!pass.passages) pass.passages.emplace(traffic_passages(pass.active));
    const IntersectionProposal proposal{scan.route, index, *stop, scan.detour ? path : path.first(0), merge};
    auto first = propose_intersection_first(scan, *peer, proposal, now_ms());
    if (!first) return {};
    return apply_crossing(scan, *peer, proposal, std::move(*first));
}

std::optional<MissionRunner::Yield> MissionRunner::apply_crossing(
    const Crossing& scan, const GrantCandidate& peer, const IntersectionProposal& proposal,
    IntersectionDecision first) {
    const auto& request = scan.request;
    const auto& pass = request.pass;
    const auto& graph = request.graph;
    const auto& node = graph.nodes[proposal.route.nodes[proposal.junction]].id;
    const auto& candidate = request.candidate;
    auto reply = passage::Reply::Deferred;
    if (first.route) {
        const auto decision = traffic::grant_decision(traffic::GrantKind::Extension, first.started,
            peer.rank.wait_ms, peer.step_attempt, peer.plan->grant_block.sample());
        reply = queue_extension(peer, std::move(*first.route), decision)
            ? passage::Reply::Reserved : passage::Reply::Refused;
    }
    if (!passage::yields_to(reply, proposal.following_merge)) return {};
    if (reply == passage::Reply::Reserved) {
        pass.record(peer);
        detour_waits_.erase(peer.mission->id);
        const auto kind = first.order.last_shared_index > first.order.junction_index
            ? "opposing passage" : "intersection";
        spdlog::info("[traffic] {} {}: {} before {} (clears {} ms, arrival {} ms)", kind, node,
            peer.mission->robot_id, candidate.mission->robot_id, first.order.clearance, first.order.arrival);
    }

    auto stop = proposal.wait_at;
    if (proposal.following_merge && stop) {
        // Только теперь доступна фактическая граница попутного робота.
        auto approach = scan.wanted;
        approach.nodes.resize(request.current.nodes.size() + stop);
        approach.edges.resize(approach.nodes.size() - 1);
        if (!traffic_gate_.check(graph, pass.check.snapshot.occupants(),
                                 pass.check.reservations.held(), approach).granted) stop = 0;
        if (stop) spdlog::info("[traffic] mission {}: approach to {} before shared junction {}",
                              candidate.mission->id, graph.nodes[proposal.route.nodes[stop]].id, node);
    }
    if (!stop) candidate.plan->base_wait.note("queue", peer.mission->robot_id, node);
    return Yield{stop, proposal.junction, proposal.following_merge};
}
