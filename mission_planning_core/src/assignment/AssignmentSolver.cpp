#include "AssignmentSolver.hpp"

#include "AssignmentPolicy.hpp"
#include "algorithms/MinCostMaxFlow.hpp"

#include <algorithm>
#include <map>
#include <string_view>

namespace mission_planning_core::assignment {

using Network = algorithms::MinCostMaxFlow;
using Routes = std::vector<estimation::RouteOption>;

// В снимке поиска нет ссылок на входные данные, таймера или состояния Control.
struct SearchState {
    SnapshotId source;
    std::vector<QueueEntry> queue;
    Routes routes;
    Network network{0};
    Network::Vertex start{};
    std::vector<Network::Edge> edges;
    bool solved{};
};

namespace {

using Index = std::map<std::string_view, std::size_t>;

bool same_problem(const SearchState& previous, const SnapshotId& source, std::span<const QueueEntry> queue,
                  const Routes& routes, TimeBudget budget) {
    if (previous.source != source || !std::ranges::equal(previous.queue, queue) ||
        previous.routes.size() != routes.size())
        return false;
    for (std::size_t i = 0; i < routes.size(); ++i) {
        budget.check_periodically(i);
        const auto& a = previous.routes[i];
        const auto& b = routes[i];
        if (a.candidate != b.candidate || a.estimate.index() != b.estimate.index() ||
            a.best_case().time != b.best_case().time ||
            a.best_case().empty_distance_m != b.best_case().empty_distance_m)
            return false;
    }
    return true;
}

Index robot_ordinals(const Routes& routes, TimeBudget budget) {
    Index robots;
    for (std::size_t i = 0; i < routes.size(); ++i) {
        budget.check_periodically(i);
        robots.try_emplace(routes[i].candidate.robot_id);
    }
    std::size_t ordinal = 0;
    for (auto& [id, index] : robots) index = ordinal++;
    return robots;
}

void build_network(SearchState& state, TimeBudget budget) {
    const auto robots = robot_ordinals(state.routes, budget);
    const auto robot_start = state.queue.size();
    const AssignmentPolicy policy(state.queue, robots.size(), state.routes);
    Index missions;
    for (std::size_t m = 0; m < state.queue.size(); ++m) missions.emplace(state.queue[m].mission_id, m);

    if (state.edges.empty()) {
        state.start = robot_start + robots.size();
        state.network = Network(state.start + 2);
        for (std::size_t m = 0; m < state.queue.size(); ++m)
            state.network.add_edge(state.start, m, 1, policy.mission_cost(m));
        for (std::size_t r = 0; r < robots.size(); ++r)
            state.network.add_edge(robot_start + r, state.start + 1, 1, 0);
    }
    state.edges.reserve(state.routes.size());
    for (std::size_t i = state.edges.size(); i < state.routes.size(); ++i) {
        budget.check_periodically(i);
        const auto& route = state.routes[i];
        const auto m = missions.at(route.candidate.mission_id);
        const auto r = robots.at(route.candidate.robot_id);
        state.edges.push_back(state.network.add_edge(m, robot_start + r, 1,
                                                     policy.route_cost(m, r, route.best_case())));
    }
}

Routes select(SearchState& state, TimeBudget budget) {
    if (state.edges.size() < state.routes.size()) build_network(state, budget);
    if (!state.solved) {
        state.network.solve(state.start, state.start + 1, budget);
        state.solved = true;
    }
    Routes selected;
    for (std::size_t i = 0; i < state.edges.size(); ++i) {
        budget.check_periodically(i);
        if (state.network.flow(state.edges[i])) selected.push_back(state.routes[i]);
    }
    budget.check();
    return selected;
}

} // namespace

Routes AssignmentSolver::solve(std::span<const QueueEntry> queue, Routes routes) {
    if (routes.empty()) return {};

    SearchState state;
    if (previous_ && same_problem(*previous_, source_, queue, routes, budget_)) {
        // Ответ прошлого цикла остаётся неизменным, даже если его используют повторно.
        state = *previous_;
    } else {
        state.source = source_;
        state.queue.assign(queue.begin(), queue.end());
        state.routes = std::move(routes);
    }
    try {
        return select(state, budget_);
    } catch (const TimeLimitReached&) {
        interrupted_ = std::make_shared<const SearchState>(std::move(state));
        throw;
    }
}

} // namespace mission_planning_core::assignment
