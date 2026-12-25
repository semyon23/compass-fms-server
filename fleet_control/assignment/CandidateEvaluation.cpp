#include "assignment/CandidateEvaluation.hpp"

#include "missions/FinishingMove.hpp"
#include "traffic/RouteContinuation.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace assignment {

CandidateEvaluator::CandidateEvaluator(const traffic::RouteScene& scene,
    std::span<const traffic::PassageRoute> routes, const traffic::AssignmentTraffic& traffic,
    std::span<const traffic::ProtectedRoute> earlier)
    : scene_(scene), routes_(routes), traffic_(traffic), earlier_(earlier) {
    // Нельзя сравнивать путь одной ревизии с резервами другой.
    if (routes.empty()) {
        for (const auto& [id, base] : scene.held)
            if (base.map == scene.graph.map_id) return;
    } else if (!traffic::checked_passages(scene, routes)) return;

    for (const auto& [base, plan, next] : routes)
        if (base.terminal_parking && base.nodes.size() != plan.nodes.size()) return;
    valid_ = true;
}

bool CandidateEvaluator::matches(const Start& start, Availability availability) const {
    const auto& graph = scene_.graph;
    if (start.robot.empty() || start.node >= graph.nodes.size()) return false;
    const auto robot = std::ranges::find(scene_.fleet, start.robot, &traffic::TrafficOccupant::robot);
    if (robot == scene_.fleet.end() || robot->map != graph.map_id) return false;

    const auto held = scene_.held.find(start.robot);
    if (availability == Availability::Idle)
        return robot->stationary && !robot->has_mission && held == scene_.held.end() &&
               robot->node == graph.nodes[start.node].id && start.edge_seconds == 0;

    // Пока цель остаётся в horizon, робот ещё не получил путь до места освобождения.
    if (!robot->has_mission || robot->stationary || held == scene_.held.end()) return false;
    const auto& base = held->second;
    const auto state = traffic_.observation(start.robot);
    if (!state.moving_order || state.moving_order->map_version != graph.version) return false;
    if (availability == Availability::LastEdge && state.confirmed_exit_edges != 1) return false;
    return base.map == graph.map_id && base.terminal_parking && base.reached < base.edges.size() &&
           state.confirmed_exit_edges == base.edges.size() - base.reached &&
           base.nodes.back() == start.node && graph.nodes[base.nodes[base.reached]].id == robot->node &&
           std::isfinite(start.edge_seconds) && start.edge_seconds >= 0 &&
           start.edge_seconds == remaining_seconds(base, scene_.router);
}

std::optional<traffic::PassageOption> CandidateEvaluator::preview(
    const Mission& job, const Start& start, const routing::Route& path) const {
    const auto& s = scene_;
    // Только в копии считаем старт занятой точкой нового заказа. Рёбра ещё не выданы.
    auto held = s.held;
    auto& base = held[start.robot];
    base = {start.robot, job.id, s.graph.map_id, s.graph.version, {start.node}};
    auto plan = base;
    plan.nodes = path.nodes;
    plan.edges = path.edges;
    plan.terminal_parking = job.steps.size() == 1;
    std::vector<traffic::PassageRoute> routes(routes_.begin(), routes_.end());
    routes.push_back({base, plan});

    const traffic::RouteScene trial{s.graph, s.router, s.window, s.fleet, held, s.exits, s.can_stop};
    using Request = traffic::ContinuationRequest;
    Request request{plan, Request::Tail::Confirmed, 0, traffic::DetourTiming::max_exit_wait};
    request.observe = [this](const auto& peer) { return traffic_.observation(peer.robot); };
    auto choice = traffic::compare_passage_routes(trial, request, routes, {}, earlier_);
    if (choice.options.empty() || choice.options.front().result == traffic::PassageOption::Result::Invalid)
        return {};
    return std::move(choice.options.front());
}

std::optional<CandidateEvaluation> CandidateEvaluator::evaluate(
    const Mission& job, const Start& start, Availability availability) const {
    const auto& graph = scene_.graph;
    if (!valid_ || job.id.empty() || job.map_id != graph.map_id || !comparable_move(job) ||
        !matches(start, availability)) return {};
    const auto goal = graph.find_node(job.steps.front().node_id);
    if (!goal) return {};

    // Для занятого робота берём только свободный путь от конца принятой base.
    const bool finishing = availability != Availability::Idle;
    auto path = traffic_.assess(scene_.router, start.robot, start.node, graph.arrival_nodes(*goal), finishing);
    if (!path) return {};
    const auto metres = cost(graph, path->route).metres;
    CandidateEvaluation result{availability, std::move(path->route), metres, path->seconds};
    if (result.arrival_seconds) *result.arrival_seconds += start.edge_seconds;

    for (const auto& [base, plan, next] : routes_) {
        if (base.robot == start.robot || plan.nodes.back() != result.approach.nodes.back()) continue;
        result.same_goal.emplace(base.robot, base.nodes.size() == plan.nodes.size()
            ? traffic::PassageClaim::Base : traffic::PassageClaim::Horizon);
    }

    // Не моделируем второй заказ в момент, когда первый ещё выполняется.
    if (finishing || result.approach.edges.empty()) return result;
    result.departure = preview(job, start, result.approach);
    if (!result.departure) return {};
    const auto& score = result.departure->score;
    if (!score || !score->usable) result.arrival_seconds.reset();
    return result;
}

} // namespace assignment
