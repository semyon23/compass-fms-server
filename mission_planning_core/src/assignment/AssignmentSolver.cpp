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
    AssignmentResource resource{};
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

Index resource_ordinals(const SearchState& state, TimeBudget budget) {
    const auto& routes = state.routes;
    Index resources;
    for (std::size_t i = 0; i < routes.size(); ++i) {
        budget.check_periodically(i);
        resources.try_emplace(resource_id(routes[i].candidate, state.resource));
    }
    std::size_t ordinal = 0;
    for (auto& [id, index] : resources) index = ordinal++;
    return resources;
}

void build_network(SearchState& state, TimeBudget budget) {
    const auto resources = resource_ordinals(state, budget);
    const auto resource_start = state.queue.size();
    const AssignmentPolicy policy(state.queue, resources.size(), state.routes);
    Index missions;
    for (std::size_t m = 0; m < state.queue.size(); ++m) missions.emplace(state.queue[m].mission_id, m);

    if (state.edges.empty()) {
        state.start = resource_start + resources.size();
        state.network = Network(state.start + 2);
        for (std::size_t m = 0; m < state.queue.size(); ++m)
            state.network.add_edge(state.start, m, 1, policy.mission_cost(m));
        for (std::size_t r = 0; r < resources.size(); ++r)
            state.network.add_edge(resource_start + r, state.start + 1, 1, 0);
    }
    state.edges.reserve(state.routes.size());
    for (std::size_t i = state.edges.size(); i < state.routes.size(); ++i) {
        budget.check_periodically(i);
        const auto& route = state.routes[i];
        const auto m = missions.at(route.candidate.mission_id);
        const auto r = resources.at(resource_id(route.candidate, state.resource));
        state.edges.push_back(state.network.add_edge(m, resource_start + r, 1,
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
    if (previous_ && previous_->resource == resource_ && same_problem(*previous_, source_, queue, routes, budget_)) {
        // Ответ прошлого цикла остаётся неизменным, даже если его используют повторно.
        state = *previous_;
    } else {
        state.source = source_;
        state.resource = resource_;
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
