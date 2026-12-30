#include "coordination/flow/Traffic.hpp"

#include <algorithm>

namespace traffic_planning_core::flow {
namespace {

CorridorEntry entry_at(const ExecutionState& path, std::size_t edge) {
    return {path.id.robot_id, path.id.order_id, path.id.step_id, edge + 1, path.edges[edge]};
}

bool is_node(const ReservationSpace& space) {
    return std::ranges::any_of(space.resources, [](const auto& use) {
        return std::holds_alternative<NodeUse>(use);
    });
}

// Защищаем выезд до первой допустимой остановки, где хвост уже вне участка.
// Прогноз не создаёт право на въезд и не освобождает выданные права.
using ExitPath = std::vector<const ReservationSpace*>;

void append_exit(ExitPath& exit, const Section& section, std::size_t index, const Participant& holder) {
    const auto& records = holder.records;
    if (!holder.report.accepted) return;
    bool inside = records.occupancy && section.geometry.touches(records.occupancy->space.area);
    bool leaving = false;
    for (const auto& plan : records.planned) {
        const auto& space = plan.space;
        const bool node = is_node(space);
        if (!node) {
            const bool along = std::ranges::any_of(space.resources, [&](const auto& resource) {
                const auto* use = std::get_if<SectionUse>(&resource);
                return use && use->index == index;
            });
            if (along) inside = true;
            else if (inside) leaving = true;
        }
        if (!inside) continue;
        exit.push_back(&space);
        if (leaving && node && holder.can_hold(space) && !section.geometry.touches(space.area)) break;
    }
}

ExitPath exits_for(const Traffic& traffic, std::size_t index) {
    ExitPath exits;
    const auto& section = traffic.sections[index];
    for (const auto& [id, direction] : section.rights) {
        const auto holder = traffic.robots.find(id);
        if (holder != traffic.robots.end()) append_exit(exits, section, index, holder->second);
    }
    return exits;
}

std::size_t waiting_point(const Participant& robot, std::size_t entry, const ExitPath& exits) {
    auto stop = robot.execution.base_end;
    for (const auto& plan : robot.records.planned) {
        const auto& space = plan.space;
        if (space.visit <= robot.execution.base_end) continue;
        if (space.visit > entry) break;
        if (std::ranges::any_of(exits, [&](const auto* exit) {
            return space.area.overlaps(exit->area, std::max(space.minimum_gap_m, exit->minimum_gap_m));
        })) break;
        if (is_node(space) && robot.can_hold(space)) stop = space.visit;
    }
    return stop;
}

// Выезд через общий узел может ещё мешать повороту после освобождения самого коридора.
// Это тот же встречный поток. Его фактический контур по-прежнему проверяет Trial.
bool leaving_section(const Traffic& traffic, const std::string& id, std::size_t section) {
    const auto it = traffic.robots.find(id);
    if (it == traffic.robots.end()) return false;
    const auto& robot = it->second;
    const auto& sample = robot.report.accepted;
    if (!sample || !sample->visit) return false;
    const auto& incoming = robot.execution.edges[sample->visit - 1];
    return traffic.use(incoming).index == section;
}

bool clear_approach(const Traffic& traffic, const Participant& robot, std::size_t edge,
                    std::size_t index, const PlanningResult& result) {
    const auto& path = robot.execution;
    if (std::ranges::any_of(path.operations, [edge](const auto& op) { return op.visit <= edge; })) return false;
    const auto& context = *path.surroundings;
    if (context.first_blocked_edge && *context.first_blocked_edge <= edge) return false;
    const auto blocker = result.blockers.find(path.id.robot_id);
    if (blocker != result.blockers.end() && blocker->second.requested_visit <= edge &&
        !traffic.sections[index].rights.contains(blocker->second.owner) &&
        !leaving_section(traffic, blocker->second.owner, index)) return false;
    if (context.occupied.empty()) return true;
    for (const auto& plan : robot.records.planned) {
        const auto& space = plan.space;
        if (space.visit <= path.base_end) continue;
        if (space.visit > edge) break;
        if (std::ranges::any_of(context.occupied, [&](const auto& area) { return space.area.overlaps(area); })) {
            return false;
        }
    }
    return true;
}

bool lateral_entry(const Traffic& traffic, const ExecutionState& path, std::size_t edge, std::size_t index) {
    if (edge != path.base_end + 1) return false;
    const auto& graph = traffic.request.environment.network();
    const auto& from = graph.edges.at(path.edges[edge]).edge.from;
    const auto merge = traffic.junctions.find(from);
    return merge != traffic.junctions.end() && std::ranges::find(merge->second, index) != merge->second.end();
}

} // namespace

void Traffic::collect_requests(Participant& robot, const PlanningResult& result) {
    const auto& path = robot.execution;
    if (!robot.ready() || !path.surroundings || path.base_end >= path.edges.size()) return;
    const auto& sample = *robot.report.accepted;
    const bool arrived = !sample.edge_id && sample.visit == path.base_end;
    const auto& history = request.state.flow.waiting_since;
    for (auto edge = path.base_end; edge < path.edges.size(); ++edge) {
        if (robot.proposal && !robot.follows_route(edge)) return;
        if (!robot.can_take(request.environment.network(), edge)) return;
        const auto next = use(path.edges[edge]);
        auto& section = sections[next.index];
        if (section.rights.contains(path.id.robot_id)) continue;
        const bool opposing = !section.rights.empty() && section.rights.begin()->second != next.forward;
        if (opposing && edge > path.base_end) {
            robot.approach_end = waiting_point(robot, edge, exits_for(*this, next.index));
        }

        // Продление до точки ожидания допустимо заранее. Очередь начинается только по факту прибытия.
        const bool at_entry = edge == path.base_end || robot.approach_end == path.base_end ||
            lateral_entry(*this, path, edge, next.index);
        if (arrived && (at_entry || !history.empty())) {
            const auto entry = entry_at(path, edge);
            const auto prior = history.find(entry);
            if ((at_entry || prior != history.end()) && clear_approach(*this, robot, edge, next.index, result)) {
                const auto since = prior == history.end() ? request.snapshot.now : prior->second;
                section.demands.push_back({entry, next.forward, since, robot.priority()});
                review.memory.waiting_since.emplace(entry, since);
            }
        }
        if (opposing) return;
    }
}

} // namespace traffic_planning_core::flow
