#include "coordination/Pbs.hpp"
#include "coordination/Selection.hpp"

#include <algorithm>
#include <deque>

namespace traffic_planning_core::coordination {
namespace {

struct Task {
    Branch branch;
    std::optional<std::string> replan{};
    Route alternative{};
};

class Search {
public:
    Search(GroupProposal& group, const Starts& starts, const IndividualRoutes& routes,
           const GroupSearchOptions& options, const PriorityPolicy& policy, const NewDependency& outside)
        : group_(group), starts_(starts), routes_(routes), options_(options), policy_(policy),
          outside_(outside), selection_(starts, policy) {}

    std::optional<std::string> run() {
        Branch initial;
        Branch retained;
        group_.clearances = policy_.clearance.requests();
        bool different = false;
        for (const auto& id : group_.members) {
            const auto it = starts_.find(id);
            if (it == starts_.end() || policy_.clearance.deferred(id)) continue;
            const auto& start = it->second;
            if (start.error) {
                group_.failure = start.error;
                group_.limited = *start.error == PlanningError::SearchLimitReached;
                return {};
            }
            group_.limited |= start.limited;
            initial.paths.emplace(id, start.initial);
            retained.paths.emplace(id, start.retained ? start.retained : start.initial);
            different |= start.retained && start.retained != start.initial;
        }
        std::deque<Task> queue;
        if (different) queue.push_back({std::move(retained)});
        queue.push_back({std::move(initial)});
        if (auto other = explore(queue)) return other;
        if (!selection_.write(group_, options_.switch_margin)) {
            group_.failure = group_.limited ? PlanningError::SearchLimitReached : failure_;
            if (!group_.limited) {
                for (auto& request : group_.clearances) request.status = ClearanceStatus::NoExit;
            }
        }
        return {};
    }

private:
    std::expected<Route, PlanningError> resolve(const Task& task, std::deque<Task>& queue) const {
        if (task.alternative) return task.alternative;
        const auto& robot = *task.replan;
        const auto& start = starts_.at(robot);
        const auto fastest = routes_.replan(start, task.branch);
        const auto& path = task.branch.paths.at(robot)->edges;
        if (!fastest || (*fastest)->edges == path) return fastest;
        // Локально быстрый объезд может задержать соседей. Сравним с ожиданием на том же пути.
        queue.push_back({task.branch, robot, *fastest});
        return routes_.replan(start, task.branch, path);
    }

    std::optional<std::string> explore(std::deque<Task>& queue) {
        while (!queue.empty()) {
            if (group_.branches >= options_.max_branches) {
                group_.limited = true;
                break;
            }
            ++group_.branches;
            auto task = std::move(queue.front());
            queue.pop_front();
            if (task.replan) {
                const auto route = resolve(task, queue);
                if (!route) {
                    if (route.error() == PlanningError::SearchLimitReached) group_.limited = true;
                    if (route.error() == PlanningError::RouteOutOfRange) failure_ = route.error();
                    continue;
                }
                if (auto other = outside_(*task.replan, **route)) return other;
                task.branch.paths.at(*task.replan) = *route;
                if (cyclic(task.branch)) continue;
            }
            expand(std::move(task.branch), queue);
        }
        return {};
    }

    void expand(Branch branch, std::deque<Task>& queue) {
        // Изменение времени ведущего может нарушить уже выбранную очередность дальше по цепочке.
        for (const auto& order : branch.orders) {
            if (satisfied(branch.paths, order)) continue;
            const auto dependent = order.after.robot_id;
            queue.push_back({std::move(branch), dependent});
            return;
        }
        auto conflict = first_conflict(branch.paths);
        if (!conflict) {
            if (auto accepted = selection_.consider(branch); !accepted) failure_ = accepted.error();
            return;
        }
        if (policy_.reverse(*conflict, branch.paths)) std::swap(conflict->before, conflict->after);
        for (int direction = 0; direction < 2; ++direction) {
            auto child = branch;
            child.orders.push_back(*conflict);
            queue.push_back({std::move(child), conflict->after.robot_id});
            std::swap(conflict->before, conflict->after);
        }
    }

    GroupProposal& group_;
    const Starts& starts_;
    const IndividualRoutes& routes_;
    const GroupSearchOptions& options_;
    const PriorityPolicy& policy_;
    const NewDependency& outside_;
    Selection selection_;
    PlanningError failure_{PlanningError::NoCompatibleSchedule};
};

} // namespace

std::optional<std::string> solve(GroupProposal& group, const Starts& starts, const IndividualRoutes& routes,
                                 const GroupSearchOptions& options, const PriorityPolicy& policy,
                                 const NewDependency& outside) {
    return Search(group, starts, routes, options, policy, outside).run();
}

} // namespace traffic_planning_core::coordination
