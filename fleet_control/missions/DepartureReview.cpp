#include "missions/DepartureReview.hpp"
#include "traffic/JointBase.hpp"

traffic::ProtectedRoute MissionRunner::DepartureReview::proposed(const Member& member, std::size_t count) const {
    auto base = runner.traffic_routes_.at(member.candidate.mission->robot_id);
    base.edges.insert(base.edges.end(), member.edges.begin(), member.edges.begin() + count);
    base.nodes.insert(base.nodes.end(), member.nodes.begin() + 1, member.nodes.begin() + count + 1);
    return base;
}

bool MissionRunner::DepartureReview::can_hold(
    const GrantCandidate& c, std::uint32_t node, bool final) const {
    const auto& graph = scene.graph;
    return passages.can_wait(graph.map_id, graph.nodes[node].id, c.mission->robot_id) &&
           runner.stop_admitted(*c.mission, *c.plan, c.step, node, final, false);
}

bool MissionRunner::DepartureReview::together(std::span<const std::size_t> lengths) const {
    std::vector<traffic::ProtectedRoute> trials;
    for (std::size_t i = 0; i < lengths.size(); ++i)
        if (lengths[i]) trials.push_back(proposed(members[i], lengths[i]));

    std::map<std::string, traffic::ProtectedRoute> routes;
    for (const auto& base : held)
        if (!routes.emplace(base.robot, base).second) return false;
    const auto clear = [&](std::span<const traffic::RequiredDeparture> exits) {
        return !traffic::joint_base_issue(scene.graph, router, scene.fleet, routes, trials, exits);
    };
    return clear({}) && runner.with_joint_exits(scene.graph, {}, [&](auto&, auto, auto exits) {
        return clear(exits);
    });
}

std::vector<traffic::QueueApproach> MissionRunner::DepartureReview::following(
    std::span<const traffic::StoppedPassage> stopped) const {
    std::vector<traffic::QueueApproach> result;
    const auto& graph = scene.graph;
    // Ищем только на первом ребре каждого ведущего. Чужой будущий шаг,
    // пауза и неподтверждённое продление не создают новую очередь.
    for (std::size_t i = 0; i < stopped.size(); ++i) {
        const auto nodes = stopped[i].nodes;
        const auto [begin, end] = requests.equal_range(
            {graph.map_id, graph.nodes[nodes[0]].id, graph.nodes[nodes[1]].id});
        for (auto it = begin; it != end; ++it) {
            const auto& c = it->second;
            const auto& m = *c.mission;
            if (m.current_step != static_cast<int>(c.step) || m.transit_yield || c.step_attempt > 1 ||
                c.plan->traffic_version != graph.version || runner.extensions_.contains(m.id) ||
                std::ranges::find(stopped, m.robot_id, &traffic::StoppedPassage::robot) != stopped.end()) continue;
            const auto& base = runner.traffic_routes_.at(m.robot_id);
            const auto anchor = c.progress_at_start.opposing_anchor();
            const auto& path = c.plan->routes[c.step];
            if (!anchor || *anchor != base.edges.size() || base.nodes.empty() ||
                base.map != graph.map_id || base.version != graph.version ||
                *anchor + 1 >= path.size() || path[*anchor] != graph.nodes[base.nodes.back()].id ||
                c.plan->edges[c.step].size() + 1 != path.size()) continue;
            const auto motion = runner.detour_observation(graph, base, planner.forecast, now_ms);
            const auto route = requested_path(graph, c, base);
            const auto stop = [&](auto node) { return can_hold(c, node, node == route.nodes.back()); };
            if (auto q = traffic::queue_approach(planner.grant_window, scene, held, stopped, i,
                    {base, route, motion, c.plan->progress[c.step].revision(), stop}))
                result.push_back(std::move(*q));
        }
    }
    return result;
}

std::optional<traffic::DepartureComparison> MissionRunner::DepartureReview::compare(
    std::span<const traffic::PassageTiming> bids, std::span<const traffic::StoppedPassage> stopped,
    const traffic::PassageExit& first, std::span<const std::size_t> order) const {
    const traffic::DepartureChecks checks{
        [&](auto i, auto end) { return can_hold(members[i].candidate, members[i].nodes[end], false); },
        [&](auto lengths) { return together(lengths); }
    };
    const auto& window = planner.grant_window;
    auto options = traffic::compare_departures(window, scene, bids, stopped, first, order, checks);
    if (!options) return {};
    traffic::choose_departure(window, scene, stopped, bids, first, checks, following(stopped), *options);
    return options;
}
