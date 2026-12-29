#include "coordination/GroupSearch.hpp"
#include "coordination/Pbs.hpp"
#include "conflicts/ConflictDetector.hpp"

#include <algorithm>
#include <set>

namespace traffic_planning_core::coordination {
namespace {

using Trials = std::vector<conflicts::Alternative>;

bool contains(const Members& members, const std::string& id) {
    return std::ranges::binary_search(members, id);
}

struct Component {
    Members members;
    std::size_t spent{};
    std::optional<GroupProposal> result{};
};

class Groups {
public:
    Groups(const PlanningSnapshot& snapshot, const ReservationTable& live, const Starts& starts)
        : snapshot_(snapshot), live_(live), starts_(starts) {
        for (const auto& [id, start] : starts) {
            if (start.clearance) {
                // Только участок препятствия связывает заявки. Диагностический путь после него не выбран.
                const auto& schedule = *start.free->schedule;
                const auto& point = start.clearance->waiting.passage;
                const auto index = 2 * (point.visit - schedule.start_visit) - (point.on_lane ? 1 : 0);
                initial_.push_back({id, {&schedule.reservations.at(index), 1}});
            }
            if (start.initial) initial_.push_back({id, start.initial->schedule->reservations});
            if (!start.leaders.empty()) initial_.push_back({id, start.free->schedule->reservations});
            if (start.retained && start.retained != start.initial) {
                initial_.push_back({id, start.retained->schedule->reservations});
            }
        }
        auto graph = conflicts::detect(live_, snapshot_.now, snapshot_.required_exits, initial_);
        for (auto& members : graph.groups) groups_.push_back({std::move(members)});
    }

    std::vector<GroupProposal> plan(const IndividualRoutes& routes, const PlanningRequest& request,
                                    const CheckDepartures& check) {
        const auto& options = *request.group_search;
        for (;;) {
            auto current = std::ranges::find_if(groups_, [&](const auto& item) {
                return !item.result && std::ranges::any_of(item.members, [&](const auto& id) { return starts_.contains(id); });
            });
            if (current == groups_.end()) break;
            GroupProposal proposal{current->members};
            proposal.branches = current->spent;
            const auto outside = [&](const auto& id, const auto& route) {
                return new_dependency(current->members, id, route);
            };
            const PriorityPolicy policy(request, live_, starts_, current->members);
            const auto other = solve(proposal, starts_, routes, options, policy, {outside, check});
            if (!other) {
                current->result = std::move(proposal);
                continue;
            }
            const auto neighbour = std::ranges::find_if(groups_, [&](const auto& item) {
                return contains(item.members, *other);
            });
            current->members.insert(current->members.end(), neighbour->members.begin(), neighbour->members.end());
            std::ranges::sort(current->members);
            // Укрупнение группы не обнуляет счётчик. Результат соседа требуется перепроверить.
            const auto spent = neighbour->result ? neighbour->result->branches : neighbour->spent;
            current->spent = proposal.branches + std::min(options.max_branches - proposal.branches, spent);
            groups_.erase(neighbour);
        }
        std::vector<GroupProposal> result;
        for (auto& item : groups_) {
            if (item.result) result.push_back(std::move(*item.result));
        }
        std::ranges::sort(result, {}, &GroupProposal::members);
        return result;
    }

private:
    std::optional<std::string> new_dependency(const Members& members, const std::string& id,
                                               const RouteEstimate& route) const {
        if (groups_.size() == 1) return {};
        auto trials = initial_;
        for (const auto& group : groups_) {
            if (!group.result) continue;
            for (const auto& [robot, candidate] : group.result->routes) {
                trials.push_back({robot, candidate.route.schedule->reservations});
            }
        }
        trials.push_back({id, route.schedule->reservations});
        const auto graph = conflicts::detect(live_, snapshot_.now, snapshot_.required_exits, trials);
        for (const auto& link : graph.links) {
            if (link.first == id && !contains(members, link.second)) return link.second;
            if (link.second == id && !contains(members, link.first)) return link.first;
        }
        return {};
    }

    const PlanningSnapshot& snapshot_;
    const ReservationTable& live_;
    const Starts& starts_;
    Trials initial_;
    std::vector<Component> groups_;
};

} // namespace

std::expected<std::vector<GroupProposal>, PlanningError> coordinate(
    const PlanningRequest& request, const ReservationTable& live,
    std::span<const reservations::Estimate> estimates, std::span<const Job> jobs,
    const CheckDepartures& check) {
    const auto& options = *request.group_search;
    if (options.switch_margin.count() < 0 || options.max_passes == 0) {
        return std::unexpected(PlanningError::InvalidGroupRequest);
    }
    for (const auto& [key, entry] : request.state.queue) {
        if (entry.since.count() < 0 || entry.since > request.snapshot.now) {
            return std::unexpected(PlanningError::InvalidGroupRequest);
        }
    }
    std::set<std::string> requests;
    std::set<std::string> robots;
    for (const auto& job : jobs) {
        const auto& movement = job.movement;
        if (movement.priority < MissionPriority::Low || movement.priority > MissionPriority::Critical) {
            return std::unexpected(PlanningError::InvalidGroupRequest);
        }
        if (!movement.timing || movement.request_id.empty() || !requests.insert(movement.request_id).second ||
            !robots.insert(movement.robot_id).second) return std::unexpected(PlanningError::InvalidGroupRequest);
    }
    const IndividualRoutes routes(request, live, estimates, jobs);
    Starts starts;
    for (const auto& job : jobs) {
        if (options.max_branches == 0) {
            StartRoutes start{job};
            start.error = PlanningError::SearchLimitReached;
            starts.emplace(job.robot.robot_id, std::move(start));
        } else {
            starts.emplace(job.robot.robot_id, routes.prepare(job));
        }
    }
    routes.find_departures(starts);
    return Groups(request.snapshot, live, starts).plan(routes, request, check);
}

} // namespace traffic_planning_core::coordination
