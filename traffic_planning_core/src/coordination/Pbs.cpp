#include "coordination/Pbs.hpp"
#include "coordination/ManeuverDetector.hpp"
#include "coordination/Selection.hpp"

#include <algorithm>
#include <deque>
#include <set>

namespace traffic_planning_core::coordination {
namespace {

struct Task {
    Branch branch;
    std::optional<std::string> replan{};
    Route alternative{};
    std::optional<std::size_t> next_approach{};
};

// На общем направленном отрезке порядок уже задан положением ведущего.
// После расхождения путей следующие конфликты снова решаются независимо.
bool overtakes(const Starts& starts, const Paths& paths, const PassageOrder& order) {
    const auto& ahead = order.after.robot_id;
    const auto& behind = order.before.robot_id;
    const auto& leaders = starts.at(behind).leaders;
    if (std::ranges::find(leaders, ahead) == leaders.end()) return false;
    const auto& leader = *paths.at(ahead);
    const auto& follower = *paths.at(behind);
    if (leader.edges.empty()) return false;
    const auto entry = std::ranges::find(follower.edges, leader.edges.front());
    if (entry == follower.edges.end()) return false;
    const auto shared = std::ranges::mismatch(entry, follower.edges.end(), leader.edges.begin(), leader.edges.end());
    const auto count = static_cast<std::size_t>(shared.in1 - entry);
    const auto start = follower.schedule->start_visit + (entry - follower.edges.begin());
    const auto exit = leader.schedule->start_visit + count;
    return order.before.visit >= start && order.before.visit <= start + count &&
           (order.after.visit <= exit || (order.after.on_lane && order.after.visit == exit + 1));
}

class Search {
public:
    Search(GroupProposal& group, const Starts& starts, const IndividualRoutes& routes,
           const GroupSearchOptions& options, const PriorityPolicy& policy, const BranchChecks& checks)
        : group_(group), starts_(starts), routes_(routes), options_(options), policy_(policy),
          checks_(checks), selection_(starts, policy, options.record_alternatives) {}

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
        order_approaches();
        queue.push_front({std::move(initial), {}, {}, 0});
        if (different) queue.push_front({std::move(retained)});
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
    void order_approaches() {
        std::set<std::string> pending;
        for (const auto& id : group_.members) {
            const auto start = starts_.find(id);
            if (start == starts_.end()) continue;
            ++participants_;
            if (!start->second.leaders.empty()) pending.insert(id);
        }
        // Пробуем свободный путь от головы цепочки. При цикле сохраняем исходные обходы.
        while (!pending.empty()) {
            const auto ready = std::ranges::find_if(pending, [&](const auto& id) {
                return std::ranges::none_of(starts_.at(id).leaders, [&](const auto& leader) {
                    return pending.contains(leader);
                });
            });
            const auto next = ready != pending.end() ? ready : pending.begin();
            approaches_.push_back(*next);
            pending.erase(next);
        }
    }

    void add_approaches(const Branch& branch, std::deque<Task>& queue, std::size_t begin) const {
        for (auto i = approaches_.size(); i > begin; --i) {
            const auto& id = approaches_[i - 1];
            const auto available = [&](const auto& leader) { return branch.paths.contains(leader); };
            if (!std::ranges::all_of(starts_.at(id).leaders, available)) continue;
            queue.push_front({branch, id, {}, i});
        }
    }

    std::expected<Route, PlanningError> resolve(const Task& task, std::deque<Task>& queue) const {
        if (task.alternative) return task.alternative;
        const auto& robot = *task.replan;
        const auto& start = starts_.at(robot);
        if (task.next_approach) return routes_.replan(start, task.branch, start.free->edges);
        const auto& path = task.branch.paths.at(robot)->edges;
        const auto fastest = routes_.replan(start, task.branch);
        if (!fastest || (*fastest)->edges == path) return fastest;
        // Локально быстрый объезд может задержать соседей. Сравним с ожиданием на том же пути.
        queue.push_back({task.branch, robot, *fastest});
        return routes_.replan(start, task.branch, path);
    }

    std::expected<Orders, PlanningError> schedule(Task& task, std::deque<Task>& queue) const {
        if (!task.replan) return maneuver_clearances(task.branch);
        const auto candidate = resolve(task, queue);
        if (!candidate) return std::unexpected(candidate.error());
        const auto& robot = *task.replan;
        auto& path = task.branch.paths[robot];
        path = *candidate;
        auto clearances = maneuver_clearances(task.branch);
        // После выбора пути известны все точки его встречи с ведущим. Уточняем
        // время на этом пути, чтобы повторный поиск не вернул прежний объезд.
        const auto needs_wait = [&](const PassageOrder& order) {
            return order.after.robot_id == robot && !satisfied(task.branch.paths, order);
        };
        if (std::ranges::any_of(clearances, needs_wait)) {
            const auto timed = routes_.replan(starts_.at(robot), task.branch, path->edges);
            if (!timed) return std::unexpected(timed.error());
            path = *timed;
        }
        return clearances;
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
            const auto clearances = schedule(task, queue);
            if (!clearances) {
                if (clearances.error() == PlanningError::SearchLimitReached) group_.limited = true;
                if (clearances.error() == PlanningError::RouteOutOfRange) failure_ = clearances.error();
                continue;
            }
            if (task.replan) {
                const auto& route = *task.branch.paths.at(*task.replan);
                if (auto other = checks_.outside(*task.replan, route)) return other;
                if (clearances->size() > 1 && cyclic(task.branch.paths, *clearances)) continue;
            }
            expand(task.branch, *clearances, queue);
            if (task.next_approach) {
                if (task.replan && selection_.at_lower_bound(participants_)) break;
                // Подходы наследуют проверенные пары. Как и прежде, они идут в начало очереди.
                add_approaches(task.branch, queue, *task.next_approach);
            }
        }
        return {};
    }

    void expand(Branch& branch, const Orders& clearances, std::deque<Task>& queue) {
        const auto required = routes_.dependencies(starts_, branch.paths);
        if (!required) {
            queue.push_back({branch, required.error()});
            return;
        }
        // Изменение времени ведущего может нарушить уже выбранную очередность дальше по цепочке.
        for (const auto& order : clearances) {
            if (satisfied(branch.paths, order)) continue;
            const auto dependent = order.after.robot_id;
            queue.push_back({branch, dependent});
            return;
        }
        auto conflict = first_conflict(branch);
        if (!conflict) {
            if (!required->empty()) {
                GroupProposal trial{group_.members};
                trial.clearances = group_.clearances;
                selection_.write_routes(trial, branch.paths);
                if (!checks_.departures(trial, *required)) return;
            }
            if (auto accepted = selection_.consider(branch); !accepted) failure_ = accepted.error();
            return;
        }
        if (policy_.reverse(*conflict, branch.paths)) std::swap(conflict->before, conflict->after);
        for (int direction = 0; direction < 2; ++direction) {
            if (!overtakes(starts_, branch.paths, *conflict)) {
                auto child = branch;
                child.orders.push_back(*conflict);
                queue.push_back({std::move(child), conflict->after.robot_id});
            }
            std::swap(conflict->before, conflict->after);
        }
    }

    GroupProposal& group_;
    const Starts& starts_;
    const IndividualRoutes& routes_;
    const GroupSearchOptions& options_;
    const PriorityPolicy& policy_;
    const BranchChecks& checks_;
    Selection selection_;
    Members approaches_;
    std::size_t participants_{};
    PlanningError failure_{PlanningError::NoCompatibleSchedule};
};

} // namespace

std::optional<std::string> solve(GroupProposal& group, const Starts& starts, const IndividualRoutes& routes,
                                 const GroupSearchOptions& options, const PriorityPolicy& policy,
                                 const BranchChecks& checks) {
    return Search(group, starts, routes, options, policy, checks).run();
}

} // namespace traffic_planning_core::coordination
