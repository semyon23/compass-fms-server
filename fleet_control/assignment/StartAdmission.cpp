#include "assignment/StartAdmission.hpp"
#include "missions/MissionRunner.hpp"
#include "missions/WorkPoint.hpp"

#include <algorithm>

namespace assignment {

StartAdmission::Eligible StartAdmission::eligible(const Mission& mission,
    std::span<const std::uint32_t> targets, std::optional<std::size_t> only) const {
    Eligible result;
    if (only && *only >= free.size()) return result;
    const bool simple = work_point::simple_move(mission);
    if (simple && !work_point::can_assign_move(mission, missions.active())) return result;
    const auto one = only && !simple;
    const std::size_t begin = one ? *only : 0;
    const std::size_t end = one ? begin + 1 : free.size();
    for (std::size_t i = begin; i < end; ++i) {
        const auto& robot = free[i];
        if (robot.map_id != mission.map_id ||
            (mission.yield_from.empty() && leaving.contains(robot.robot_id)) ||
            (!mission.requested_robot_id.empty() && robot.robot_id != mission.requested_robot_id))
            continue;
        const auto node = graph.find_node(robot.last_node_id);
        if (!node || !runner.work_point_assignment(mission, graph, robot.robot_id, *node))
            continue;
        // При поездке в одну точку сохраняем приоритет робота на месте.
        if (simple && std::ranges::contains(targets, *node)) {
            if (only && i != *only) return Eligible{};
            return Eligible{{i}, {*node}};
        }
        if (only && i != *only) continue;
        result.indices.push_back(i);
        result.nodes.push_back(*node);
    }
    return result;
}

std::vector<AdmittedStart> StartAdmission::collect(std::span<Mission* const> jobs) const {
    std::vector<AdmittedStart> starts;
    for (const auto* job : jobs) {
        if (job->steps.empty()) break;
        const auto goal = graph.find_node(job->steps.front().node_id);
        if (!goal) break;
        const auto allowed = eligible(*job, graph.arrival_nodes(*goal));
        for (std::size_t i = 0; i < allowed.indices.size(); ++i)
            starts.push_back({*job, {free[allowed.indices[i]].robot_id, allowed.nodes[i]}});
        // Очередь пропустит недопущенную старшую без учёта обгона.
        if (starts.empty()) break;
    }
    return starts;
}

std::optional<std::size_t> StartAdmission::recheck(const Mission& job, const SelectedStart& pick) const {
    if (!comparable_move(job) || job.map_id != graph.map_id || job.id != pick.mission ||
        pick.route.nodes.empty() || pick.route.nodes.front() != pick.start.node) return {};
    const auto robot = std::ranges::find(free, pick.start.robot, &Idle::robot_id);
    if (robot == free.end() || graph.find_node(robot->last_node_id) != pick.start.node) return {};
    const auto index = static_cast<std::size_t>(robot - free.begin());
    const auto goal = graph.find_node(job.steps.front().node_id);
    if (!goal) return {};
    const auto targets = graph.arrival_nodes(*goal);
    if (!std::ranges::contains(targets, pick.route.nodes.back()) ||
        eligible(job, targets, index).indices.empty()) return {};
    return index;
}

} // namespace assignment
