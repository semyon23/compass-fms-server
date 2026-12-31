#include "coordination/Pbs.hpp"
#include "coordination/ManeuverDetector.hpp"
#include "coordination/Selection.hpp"

#include <algorithm>
#include <deque>
#include <set>
#include <string_view>

namespace traffic_planning_core::coordination {
namespace {

struct Task {
    Branch branch;
    std::optional<std::string> replan{};
    Route alternative{};
    std::optional<std::size_t> next_approach{};
};

struct PendingDeparture {
    Departure exit;
    Route leader;
    Route follower;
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
                if (options_.max_branches == 0) group_.mark_branch_limit();
                return {};
            }
            group_.limited |= start.limited;
            initial.paths.emplace(id, start.initial);
            retained.paths.emplace(id, start.retained ? start.retained : start.initial);
            different |= start.retained && start.retained != start.initial;
        }
        std::deque<Task> queue;
        order_approaches();
        single_chain_ = !different && is_single_chain(initial.paths);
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
    bool is_single_chain(const Paths& initial) const {
        if (approaches_.size() < 2 || initial.size() != 1 || approaches_.size() + 1 != participants_) return false;
        if (!starts_.at(initial.begin()->first).leaders.empty()) return false;
        std::string_view leader = initial.begin()->first;
        for (const auto& id : approaches_) {
            const auto& leaders = starts_.at(id).leaders;
            if (leaders.size() != 1 || leaders.front() != leader) return false;
            leader = id;
        }
        return true;
    }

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
                group_.mark_branch_limit();
                break;
            }
            ++group_.branches;
            auto task = std::move(queue.front());
            queue.pop_front();
            if (!task.next_approach) check_prefixes();
            const auto clearances = schedule(task, queue);
            if (!clearances) {
                check_prefixes();
                if (clearances.error() == PlanningError::SearchLimitReached) group_.limited = true;
                if (clearances.error() == PlanningError::RouteOutOfRange) failure_ = clearances.error();
                continue;
            }
            if (task.replan) {
                const auto& route = *task.branch.paths.at(*task.replan);
                if (auto other = checks_.outside(*task.replan, route)) return other;
                if (clearances->size() > 1 && cyclic(task.branch.paths, *clearances)) continue;
            }
            expand(task, *clearances, queue);
            if (task.next_approach) {
                // Только проверенное решение без потерь для всех вытесняет каждый неполный состав.
                if (task.replan && selection_.at_lower_bound(participants_)) return {};
                // Подходы наследуют проверенные пары. Как и прежде, они идут в начало очереди.
                add_approaches(task.branch, queue, *task.next_approach);
            }
        }
        check_prefixes();
        return {};
    }

    void consider(const Branch& branch, std::span<const Departure> required) {
        if (!required.empty()) {
            GroupProposal trial{group_.members};
            trial.clearances = group_.clearances;
            selection_.write_routes(trial, branch.paths);
            if (!checks_.departures(trial, required)) return;
        }
        if (auto accepted = selection_.consider(branch); !accepted) failure_ = accepted.error();
    }

    // В простой цепочке каждое добавление сохраняет прежние пути и добавляет одну зависимость.
    // Храним только новый шаг, иначе копии всех промежуточных составов потребуют квадратичной памяти.
    bool defer_prefix(const Task& task, std::span<const Departure> required) {
        const auto& paths = task.branch.paths;
        if (!single_chain_ || !task.next_approach || !task.replan || paths.size() == participants_) return false;
        if (required.size() != prefixes_.size() + 1 || required.size() + 1 != paths.size()) return false;
        const auto exit = std::ranges::find(required, *task.replan, &Departure::follower);
        if (exit == required.end()) return false;
        prefixes_.push_back({*exit, paths.at(exit->leader), paths.at(exit->follower)});
        return true;
    }

    void check_prefixes() {
        if (prefixes_.empty()) return;
        Branch branch;
        std::vector<Departure> required;
        for (const auto& [exit, leader, follower] : prefixes_) {
            branch.paths.emplace(exit.leader, leader);
            branch.paths.emplace(exit.follower, follower);
            const auto position = std::ranges::lower_bound(required, exit.follower, {}, &Departure::follower);
            required.insert(position, exit);
            consider(branch, required);
        }
        prefixes_.clear();
    }

    void expand(Task& task, const Orders& clearances, std::deque<Task>& queue) {
        auto& branch = task.branch;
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
            if (!defer_prefix(task, *required)) consider(branch, *required);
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
    bool single_chain_{};
    std::vector<PendingDeparture> prefixes_;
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
