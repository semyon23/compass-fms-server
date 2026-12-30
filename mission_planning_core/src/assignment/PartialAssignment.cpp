#include "PartialAssignment.hpp"

#include <algorithm>
#include <map>
#include <numeric>
#include <string_view>

namespace mission_planning_core::assignment {
namespace {

using Index = std::map<std::string_view, std::size_t>;

// Индексы соответствуют очереди. Старшая заявка задаёт порядок обработки всей связанной группы.
class Dependencies {
public:
    explicit Dependencies(std::size_t size) : parent_(size) {
        std::iota(parent_.begin(), parent_.end(), std::size_t{0});
    }

    std::size_t root(std::size_t mission) {
        while (mission != parent_[mission]) {
            parent_[mission] = parent_[parent_[mission]];
            mission = parent_[mission];
        }
        return mission;
    }

    void share(Index& resources, std::string_view id, std::size_t mission) {
        const auto [it, first] = resources.try_emplace(id, mission);
        if (first) return;
        const auto a = root(it->second);
        const auto b = root(mission);
        parent_[std::max(a, b)] = std::min(a, b);
    }

private:
    std::vector<std::size_t> parent_;
};

bool active(const estimation::MissionRoutes& routes) {
    return !routes.by_robot.empty() || routes.unavailable == WaitReason::MissingEstimate;
}

} // namespace

std::vector<AssignmentGroup>
independent_groups(const AssignmentSnapshot& snapshot, std::span<const QueueEntry> queue,
                   const estimation::EstimateBatch& batch, TimeBudget budget) {
    Dependencies links(queue.size());
    Index missions, robots, targets, nodes;
    std::size_t visited = 0;
    for (std::size_t i = 0; i < queue.size(); ++i) {
        budget.check_periodically(i);
        const auto& id = queue[i].mission_id;
        const auto& routes = batch.missions.at(id);
        if (!active(routes)) continue;
        missions.emplace(id, i);
        for (const auto& [robot, route] : routes.by_robot) {
            budget.check_periodically(visited++);
            links.share(robots, robot, i);
        }
    }
    // Отсутствие оценки не доказывает, что робот свободен для другой заявки.
    for (const auto& pending : batch.missing) {
        budget.check_periodically(visited++);
        links.share(robots, pending.robot_id, missions.at(pending.mission_id));
    }

    // Две разные цели могут использовать один физический подъезд, в том числе на следующем шаге.
    for (const auto& mission : snapshot.missions) {
        budget.check_periodically(visited++);
        const auto it = missions.find(mission.mission_id);
        if (it == missions.end()) continue;
        for (const auto& step : mission.requirements.steps) {
            links.share(targets, step.target_id, it->second);
            for (const auto& arrival : step.arrivals) {
                budget.check_periodically(visited++);
                links.share(nodes, arrival.node_id, it->second);
            }
        }
    }

    std::vector<AssignmentGroup> groups;
    std::map<std::size_t, std::size_t> group_index;
    for (std::size_t i = 0; i < queue.size(); ++i) {
        budget.check_periodically(i);
        const auto& entry = queue[i];
        if (!missions.contains(entry.mission_id)) continue;
        const auto [it, first] = group_index.try_emplace(links.root(i), groups.size());
        if (first) groups.emplace_back();
        auto& group = groups[it->second];
        group.queue.push_back(entry);
        if (batch.missions.at(entry.mission_id).unavailable == WaitReason::MissingEstimate)
            group.missing_initial = true;
    }
    return groups;
}

} // namespace mission_planning_core::assignment
