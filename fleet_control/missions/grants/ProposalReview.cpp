#include "missions/grants/ProposalReview.hpp"
#include "missions/WorkPoint.hpp"
#include "traffic/DecisionRecord.hpp"

#include <algorithm>
#include <deque>
#include <format>
#include <spdlog/spdlog.h>

using traffic::ProposalIssue;

void MissionRunner::ProposalReview::queue(const PassageRanking& ranking,
        std::span<const std::size_t> order, std::span<const PassageQueue::FollowingGrant> following) noexcept {
    auto& runner = ranking.runner;
    const auto& trace = runner.pass_trace_;
    if (!trace.enabled()) return;
    try {
        std::set<std::string> maps;
        const auto select = [&](const auto& p) {
            if (trace.selected(p.candidate->mission->id)) maps.insert(p.route.map);
        };
        for (auto i : order) select(ranking.pending[i]);
        for (const auto& p : following) select(p);
        for (const auto& map : maps) {
            const auto* graph = runner.maps_.find(map);
            if (!graph) continue;
            ProposalReview review(runner, *graph, ranking.reservations);
            Offers offers;
            const auto add = [&](const auto& p) {
                if (p.route.map == map) offers.push_back({p.route, {trace.id(), p.grants_when_checked}});
            };
            for (auto i : order) {
                const auto& p = ranking.pending[i];
                if (p.route.map != map) continue;
                add(p);
                const auto& c = *p.candidate;
                // Повторное посещение цели в середине пути не завершает шаг.
                const bool final = p.detour
                    ? p.route.edges.size() == ranking.reservations.base(p.route.robot).edges.size() + p.detour->edges.size()
                    : reaches_step_end(*c.plan, c.step, p.route);
                if (final) review.completed.insert(p.route.robot);
            }
            for (const auto& p : following) add(p);
            review.compare(offers, "queue");
        }
    } catch (...) {
        // Отказ диагностики не должен отменять команду или выключать основной журнал.
    }
}

void MissionRunner::ProposalReview::before_reserve(MissionRunner& runner,
        const traffic::PassReservations& pass, const traffic::BaseGrant& grant) noexcept {
    if (!runner.pass_trace_.selected(grant.request.mission_id())) return;
    try {
        // Сюда попадают также ранние выдачи. Допуск мог сократить исходную границу.
        const auto* graph = runner.maps_.find(grant.route.map);
        const auto* job = runner.missions_.find(grant.request.mission_id());
        if (!graph || !job || !job->current_step) return;
        ProposalReview review(runner, *graph, pass);
        if (reaches_step_end(runner.plans_.at(job->id), *job->current_step, grant.route, &grant.request))
            review.completed.insert(grant.route.robot);
        Offers offers{{grant.route, review.version}};
        review.compare(offers, "before_reserve");
    } catch (...) {
        // Ошибка наблюдения не участвует в результате допуска.
    }
}

MissionRunner::ProposalReview::ProposalReview(MissionRunner& owner, const Graph& map,
                                                 const traffic::PassReservations& pass)
    : runner(owner), graph(map), version{owner.pass_trace_.id(), pass.count()},
      fleet(pass.occupants()), active(owner.missions_.active()) {}

bool MissionRunner::ProposalReview::collect(const Mission& m, Offers& offers) {
    if (m.map_id != graph.map_id || runner.is_next(m.id) ||
        (m.state != "RUNNING" && m.state != "PAUSED" && m.state != "ASSIGNED")) return true;
    const auto held = runner.traffic_routes_.find(m.robot_id);
    const auto found = runner.plans_.find(m.id);
    if (held == runner.traffic_routes_.end() || found == runner.plans_.end()) return false;
    const auto& plan = found->second;
    const auto step = static_cast<std::size_t>(m.current_step.value_or(0));
    if (step >= plan.routes.size() || step >= plan.progress.size()) return false;
    const auto& nodes = plan.routes[step];
    if (nodes.empty() || plan.traffic_version != graph.version ||
        held->second.key != std::format("{}/{}/s{}", m.id, runner.journal_attempt(m.id), step)) return false;

    const auto offer = std::ranges::find_if(offers, [&](const auto& p) { return p.route.robot == m.robot_id; });
    const auto& base = offer == offers.end() ? held->second : offer->route;
    if (base.nodes.empty() || base.nodes.back() >= graph.nodes.size()) return false;
    const auto pending = runner.extensions_.find(m.id);
    const auto* request = pending == runner.extensions_.end() ? nullptr : &pending->second.request();
    revisions[m.robot_id] = request ? request->revision() : plan.progress.at(step).revision();
    const bool final = offer == offers.end() ? reaches_step_end(plan, step, base, request) : completed.contains(m.robot_id);
    continuation(m, plan, base, step, final);
    if (offer != offers.end()) offer->route.terminal_parking = final && next_moving_step(plan, step) == plan.routes.size();
    return true;
}

void MissionRunner::ProposalReview::continuation(const Mission& m, const Plan& plan,
        const traffic::ProtectedRoute& base, std::size_t step, bool final) {
    const auto stop = base.nodes.back();
    const auto target = final ? next_moving_step(plan, step) : step;
    if (final && work_point::move_only(m)) queue_stops.emplace(stop, &m);
    if (final && target < plan.routes.size()) arrivals.emplace_back(&m, step);
    if (!final) {
        waiting.insert(plan.routes[step].back());
        if (step && base.edges.empty() && !plan.routes[step - 1].empty() &&
            plan.routes[step - 1].back() == graph.nodes[stop].id) arrivals.emplace_back(&m, step - 1);
    }
    if (target >= plan.routes.size() || plan.routes[target].empty()) return;
    const auto* timed = runner.maps_.timed_detour(m.map_id);
    const bool corridor = !final && timed && base.nodes.size() > 1 && timed->grant_window.inside_corridor(stop);
    if (!target && !corridor) return;
    const auto goal = graph.find_node(plan.routes[target].back());
    if (!goal || *goal == stop) return;
    if (!final) unfinished.emplace(m.robot_id, &m);
    paths.push_back({stop, *goal, false, m.robot_id});
}

void MissionRunner::ProposalReview::mark_queues() {
    for (auto& path : paths) {
        const auto peer = unfinished.find(path.robot);
        if (peer == unfinished.end()) continue;
        const auto at = queue_stops.find(path.goal);
        path.waits_for_goal = at != queue_stops.end() &&
            work_point::same_move_queue(*at->second, at->second->current_step.value_or(0), *peer->second);
    }
}

bool MissionRunner::ProposalReview::compatible(MissionRunner& runner, const Graph& graph,
        const traffic::PassReservations& pass, std::span<const traffic::ProtectedRoute> routes) {
    // Обе предложенные остановки промежуточные. Следующий вызов заново
    // построит продолжения, включая новый конец base второго участника.
    ProposalReview review(runner, graph, pass);
    Offers offers;
    for (const auto& route : routes) offers.push_back({route, review.version});
    const auto selected = [&](const Mission* mission) {
        return runner.pass_trace_.selected(mission->id) &&
               std::ranges::find(routes, mission->robot_id, &traffic::ProtectedRoute::robot) != routes.end();
    };
    if (!std::ranges::any_of(review.active, selected)) return !review.inspect(offers);
    return review.compare(offers, routes.size() == 1 ? "side_exit" : "joint_approach");
}

bool MissionRunner::ProposalReview::compare(Offers& offers, std::string_view stage) {
    const auto issue = inspect(offers);
    if (runner.pass_trace_.enabled()) {
        try {
            record(stage, offers, issue);
        } catch (...) {
            // Отказ журнала не меняет результат проверки.
        }
    }
    return !issue;
}

std::optional<ProposalIssue> MissionRunner::ProposalReview::inspect(Offers& offers) {
    for (const auto* m : active)
        if (!collect(*m, offers)) return ProposalIssue{ProposalIssue::Invalid, m->robot_id};
    for (const auto& p : offers)
        if (!revisions.contains(p.route.robot))
            return ProposalIssue{ProposalIssue::Invalid, p.route.robot};
    mark_queues();
    auto* router = runner.maps_.router(graph.map_id);
    if (!router) return ProposalIssue{ProposalIssue::Invalid, {}};
    const auto parked = runner.terminal_stops(graph, fleet);
    // Колбэки RequiredDeparture ссылаются на защиту до окончания проверки.
    std::deque<DepartureProtection> storage;
    std::optional<traffic::TrafficPassages> passages;
    std::vector<traffic::RequiredDeparture> exits;
    for (const auto& [mission, step] : arrivals) {
        const auto& plan = runner.plans_.at(mission->id);
        if (!waiting.contains(plan.routes[step].back())) continue;
        auto exit = runner.required_departure(graph, *mission, plan, step, active, parked, storage.emplace_back(), passages);
        if (!exit) return ProposalIssue{ProposalIssue::Invalid, mission->robot_id};
        exits.push_back(std::move(*exit));
    }
    const traffic::ProposalCheck check{graph, *router, fleet, runner.traffic_routes_, version};
    return check.inspect(offers, paths, exits);
}

void MissionRunner::ProposalReview::record(std::string_view stage, const Offers& offers,
                                           const std::optional<ProposalIssue>& issue) const {
    static constexpr std::array reasons{"stale", "invalid", "occupied", "departure", "continuation"};
    nlohmann::json row{{"pass", version.pass}, {"grants", version.grants}, {"stage", stage},
                       {"map", graph.map_id}, {"version", graph.version}, {"revisions", revisions},
                       {"result", issue ? reasons.at(issue->stage) : "no_conflict_found"}};
    for (const auto& offer : offers)
        row["proposals"].push_back({{"route", offer.route}, {"checked_at", offer.checked.grants}});
    if (issue) {
        row["robot"] = issue->robot;
        row["resource"] = issue->resource;
        row["owner"] = issue->owner;
    }
    spdlog::info("[proposal-check] {}", row.dump());
}
