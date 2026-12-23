#include "missions/PassageRanking.hpp"

#include "missions/ExitConfirmation.hpp"
#include "traffic/ClearBeforeDetour.hpp"
#include "traffic/MergeOrder.hpp"
#include "traffic/StepIntent.hpp"

#include <algorithm>
#include <stdexcept>
#include <spdlog/spdlog.h>

std::vector<std::size_t> MissionRunner::PassageRanking::choose() const {
    if (pending.size() != bids.size()) throw std::logic_error("missing passage proposal");
    const auto prefer = [&](auto first, auto other) { return prefer_exit(first, other); };

    // Сопоставляем объезд с выездом по первому занятому узлу и карте.
    // Две короткие base могут ещё не иметь общего перекрёстка.
    Departures departures;
    if (std::ranges::any_of(pending, [](const auto& p) { return p.bypassed_node.has_value(); })) {
        for (std::size_t i = 0; i < pending.size(); ++i) {
            const auto& p = pending[i];
            if (!p.detour && p.grants_when_checked == grants && bids[i].can_go_first &&
                p.route.reached < p.route.edges.size() && !p.candidate->mission->transit_yield)
                departures.emplace(Departures::key_type{p.candidate->mission->map_id, p.route.nodes[p.route.reached]}, i);
        }
    }
    if (departures.empty()) return traffic::junction_order(bids, prefer);
    return traffic::junction_order(bids, prefer, [&](auto i) { return review_after(i, departures); });
}

bool MissionRunner::PassageRanking::direct(const PendingGrant& p) const {
    return !p.detour && !p.group_first && !p.side_exit && !p.common_approach &&
           !p.before_conflict && !p.rolling_junction && !p.following_approach_exit &&
           !p.departure_order && p.approach_after.empty() && !runner.passage_order_.view().in_group(p.route);
}

bool MissionRunner::PassageRanking::prefer_exit(std::size_t first, std::size_t other) const {
    const auto& turn = pending[first];
    const auto& exit = pending[other];
    // junction_order допускает сравнение только двух готовых заявок одного ранга.
    if (grants == linked_at && !linked.empty() && direct(turn) && direct(exit)) {
        if (auto swap = traffic::linked_preference(linked, turn.route, exit.route)) {
            pending[*swap ? other : first].linked_first = true;
            return *swap;
        }
    }
    if (!turn.direct || exit.detour || turn.grants_when_checked != grants ||
        exit.grants_when_checked != grants) return false;
    const auto& a = *turn.candidate->mission;
    auto* router = runner.maps_.router(a.map_id);
    if (!router || a.priority != exit.candidate->mission->priority) return false;
    if (turn.detour) return before_detour(first, other, *router);

    // Для двух прямых выдач проверяем переход на следующий шаг, затем старт и слияние.
    const auto choice = step_preference(first, other);
    if (choice != Preference::Unresolved) return choice == Preference::Yield;
    if (first_step(turn, exit, *router)) return true;
    return exit.direct && traffic::prefer_merge(*router,
        {*turn.direct, turn.route.edges.size(), bids[first]},
        {*exit.direct, exit.route.edges.size(), bids[other]});
}

bool MissionRunner::PassageRanking::plain_exit(std::size_t i) const {
    const auto& p = pending[i];
    const auto& c = *p.candidate;
    const auto& m = *c.mission;
    return !p.detour && !p.group_first && !p.clears_for && !p.common_approach &&
           !p.following_approach_exit && !p.before_conflict && !p.rolling_junction &&
           p.shared.none() && p.approach_after.empty() && !p.departure_order &&
           !m.transit_yield && m.yield_from.empty() && bids[i].can_go_first &&
           !bids[i].junctions.empty() && snapshot.healthy(m.robot_id) &&
           runner.confirmed_boundary(m, *c.plan, c.step, *runner.maps_.find(m.map_id));
}

MissionRunner::PassageRanking::Preference MissionRunner::PassageRanking::step_preference(
    std::size_t first, std::size_t other) const {
    const auto& turn = pending[first];
    const auto& exit = pending[other];
    const auto starts_step = [&](const auto& p) {
        return p.candidate->step > 0 && reservations.base(p.route.robot).edges.empty();
    };
    if ((!starts_step(turn) && !starts_step(exit)) || !plain_exit(first) || !plain_exit(other))
        return Preference::Unresolved;
    const auto path = [](const auto& p) -> traffic::IntersectionApproach {
        return {std::span(p.nodes).subspan(p.reached), std::span(p.edges).subspan(p.reached), 0};
    };
    const auto& window = runner.maps_.timed_detour(turn.candidate->mission->map_id)->grant_window;
    const auto loss = traffic::step_order(window, path(turn.route), path(exit.route));
    if (!loss) return Preference::Unresolved;
    // При близких оценках сохраняем старшинство и больше не меняем порядок.
    return loss->prefer_peer(turn.candidate->rank, exit.candidate->rank) ? Preference::Yield : Preference::Keep;
}

bool MissionRunner::PassageRanking::first_step(
    const PendingGrant& turn, const PendingGrant& exit, routing::Router& router) const {
    // Объезд из AddMission уже записан в плане и выглядит как продление.
    const auto& start = *turn.candidate;
    const auto& a = *start.mission;
    const auto& b = *exit.candidate;
    if (start.step != 0 || !start.plan->traffic_detours[0] ||
        !reservations.base(a.robot_id).edges.empty() || !snapshot.healthy(a.robot_id) ||
        !snapshot.healthy(b.mission->robot_id) || b.mission->transit_yield) return false;
    const auto* graph = runner.maps_.find(a.map_id);
    const auto* planner = runner.maps_.timed_detour(a.map_id);
    const auto node = turn.direct->nodes.front();
    if (!passages) passages.emplace(runner.traffic_passages(active));
    if (!graph || !planner || !runner.at_tail_boundary(a, *start.plan, 0, *graph) ||
        !runner.confirmed_boundary(*b.mission, *b.plan, b.step, *graph) ||
        !passages->can_wait(a.map_id, graph->nodes[node].id, a.robot_id) ||
        !runner.stop_admitted(a, *start.plan, 0, node, false, false) ||
        !traffic::prefer_start_after_exit(*graph, router, planner->grant_window, snapshot.occupants(),
            reservations.held(), *turn.direct, exit.route, start.rank, b.rank)) return false;
    spdlog::info("[traffic] prefer exit of {} before first base of {}", b.mission->id, a.id);
    return true;
}

bool MissionRunner::PassageRanking::before_detour(
    std::size_t first, std::size_t other, const routing::Router& router) const {
    const auto& turn = pending[first];
    auto& exit = pending[other];
    const auto& a = *turn.candidate->mission;
    const auto& b = *exit.candidate;
    const auto* graph = runner.maps_.find(a.map_id);
    if (!graph || !exit.group_first || !exit.shared.any() ||
        !runner.confirmed_boundary(*b.mission, *b.plan, b.step, *graph)) return false;
    const auto budget = traffic::clear_before_detour(*graph, router, snapshot.occupants(), reservations.held(),
        *turn.direct, *turn.detour, exit.route, bids[first], bids[other]);
    if (!budget) return false;
    const auto prior = runner.detour_waits_.find(a.id);
    const auto until = traffic::ExitConfirmation::deadline(traffic::GrantClock::now(), *budget,
        bids[other].stop_at + traffic::passage_margin,
        prior == runner.detour_waits_.end() ? nullptr : &prior->second);
    if (!until) return false;
    // Ожидание подтверждения начнётся только после фактической выдачи соседу.
    exit.clears_for = turn.candidate;
    exit.until = *until;
    return true;
}

std::optional<std::size_t> MissionRunner::PassageRanking::review_after(
    std::size_t i, const Departures& departures) const {
    auto& turn = pending[i];
    if (!turn.bypassed_node || turn.grants_when_checked != grants) return {};
    const auto& path = *turn.direct;
    const auto at = *turn.bypassed_node;
    const auto found = departures.find({path.map, path.nodes[at]});
    if (found == departures.end()) return {};
    const auto& exit = pending[found->second];
    const auto& a = *turn.candidate;
    const auto& b = *exit.candidate;
    const auto* graph = runner.maps_.find(path.map);
    const auto* router = runner.maps_.router(path.map);
    if (!graph || !router || a.mission->priority != b.mission->priority || a.rank.score != b.rank.score ||
        !runner.confirmed_boundary(*b.mission, *b.plan, b.step, *graph) ||
        !traffic::recheck_after_extension(*router, path, at, *turn.detour,
            turn.route.edges.size() - path.reached, exit.route) ||
        !runner.stop_admitted(*a.mission, *a.plan, a.step, path.nodes[path.reached], false, false)) return {};
    turn.review_after = found->second;
    return turn.review_after;
}
