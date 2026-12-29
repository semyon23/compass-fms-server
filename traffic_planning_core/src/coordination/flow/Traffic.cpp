#include "coordination/flow/Traffic.hpp"
#include "motion/Continuation.hpp"
#include "motion/MotionAssessment.hpp"

#include <algorithm>

namespace traffic_planning_core::flow {

bool Participant::pending() const {
    return execution.command_pending || (records.route && records.route->pending);
}

bool Participant::ready() const {
    if (report.base_needs_review || !report.accepted || pending() || records.unbounded) return false;
    const auto status = report.accepted->status;
    if (status != MotionStatus::Ready && status != MotionStatus::Moving) return false;
    return std::ranges::none_of(execution.operations, [&](const auto& op) { return op.visit <= execution.base_end; });
}

bool Participant::follows_route(std::size_t edge) const {
    if (!movement) return true;
    const auto i = edge - execution.base_end;
    return proposal && i < proposal->edges.size() && proposal->edges[i] == execution.edges[edge];
}

bool Participant::scheduled_wait(std::size_t edge) const {
    if (!movement || !proposal || !proposal->schedule) return false;
    const auto& start = proposal->schedule->visits.at(edge - execution.base_end);
    return !start.departure || *start.departure > start.arrival;
}

MissionPriority Participant::priority() const {
    return movement ? movement->priority : MissionPriority::Normal;
}

Traffic::Traffic(const PlanningRequest& input, const PlanningResult& result)
    : request(input), live(result.reservations), resources_(input.environment.network(), input.snapshot) {
    build_sections();
    collect_participants(result);
    for (const auto& [id, records] : live.robots) {
        if (records.occupancy) {
            collect_rights(id, records.occupancy->space, true);
            retain_tail(id, records.occupancy->space.area);
        }
        for (const auto& claim : records.committed) collect_rights(id, claim.space, false);
    }
    for (const auto& [id, robot] : robots) {
        const auto& path = robot.execution;
        if (!robot.ready() || path.base_end >= path.edges.size()) continue;
        if (robot.proposal && !robot.follows_route(path.base_end)) continue;
        // Пока продление не требуется, дальний вход не закрывает поток и не набирает возраст.
        // Уже занятые, выданные и неподтверждённые участки учтены выше независимо от этого порога.
        if (!motion::extension_due(robot.report, path.base_end)) continue;
        collect_demand(robot, path.base_end);

        // Боковая заявка касается и подхода, и общего участка сразу за слиянием.
        const auto& edge = path.edges[path.base_end];
        const auto& node = request.environment.network().edges.at(edge).edge.to;
        const auto merge = junctions.find(node);
        const auto after = path.base_end + 1;
        if (merge == junctions.end() || after >= path.edges.size()) continue;
        const auto next = use(path.edges[after]).index;
        if (next != use(edge).index && std::ranges::find(merge->second, next) != merge->second.end() &&
            robot.follows_route(after)) collect_demand(robot, after);
    }
    for (std::size_t i = 0; i < sections.size(); ++i) decide_direction(*this, i);
}

void Traffic::build_sections() {
    const auto& graph = request.environment.network();
    review.sections.resize(graph.sections.size());
    for (const auto& section : graph.sections) {
        for (std::size_t i = 1; i < section.lanes.size(); ++i) {
            const auto link = section.lanes[i];
            const auto& lane = graph.lanes.at(link.lane);
            const auto& node = link.forward ? lane.from : lane.to;
            if (graph.nodes.at(node).neighbours.size() > 2) junctions[node].push_back(sections.size());
        }
        sections.push_back({SectionGeometry(graph, section)});
    }
}

void Traffic::collect_participants(const PlanningResult& result) {
    for (const auto& robot : request.snapshot.robots) {
        const auto& pose = live.robots.at(robot.robot_id).occupancy;
        if (!pose || !pose->confirmed || !robot.geometry) continue;
        const auto& profiles = request.environment.profiles();
        const auto it = profiles.find(robot.geometry->profile_id);
        if (it != profiles.end()) clearance_.emplace(robot.robot_id, it->second.margins.clearance_m);
    }
    const auto& executions = request.snapshot.executions;
    for (std::size_t i = 0; i < executions.size(); ++i) {
        const auto& id = executions[i].id.robot_id;
        robots.emplace(id, Participant{executions[i], result.motion[i], live.robots.at(id)});
    }
    for (const auto& movement : request.snapshot.movements) {
        const auto it = robots.find(movement.robot_id);
        if (it != robots.end()) it->second.movement = &movement;
    }
    for (const auto& group : result.proposals) {
        for (const auto& [id, route] : group.routes) {
            const auto it = robots.find(id);
            if (it != robots.end()) it->second.proposal = &route.route;
        }
    }
}

double Traffic::additional_gap(double minimum, const std::string& first, const std::string& second) const {
    // Только подтверждённый профиль позволяет вычесть уже включённый в контур зазор.
    const auto included = [&](const auto& id) {
        const auto it = clearance_.find(id);
        return it == clearance_.end() ? 0. : it->second;
    };
    return std::max(0., minimum - included(first) - included(second));
}

SectionUse Traffic::use(const std::string& edge) const {
    return resources_.section(request.environment.network().edges.at(edge));
}

const TrafficSection& Traffic::definition(std::size_t index) const {
    return request.environment.network().sections.at(index);
}

std::optional<SectionUse> Traffic::return_at_tip(const std::string& id) const {
    const auto it = robots.find(id);
    if (it == robots.end() || !it->second.report.accepted) return {};
    const auto& robot = it->second;
    const auto& sample = *robot.report.accepted;
    const auto& path = robot.execution;
    const auto& graph = request.environment.network();
    if (!motion::returns_from_tip(graph, path, sample.visit)) return {};
    const auto& next = graph.edges.at(path.edges[sample.visit]);
    if (sample.visit == path.base_end && (!robot.ready() || sample.speed_mps != 0.)) return {};
    return resources_.section(next);
}

void Traffic::collect_rights(const std::string& id, const ReservationSpace& space, bool occupied) {
    // У одного робота хвост на входном ребре и начало возврата занимают тот же проезд.
    const auto turn = occupied ? return_at_tip(id) : std::nullopt;
    for (const auto& resource : space.resources) {
        if (const auto* node = std::get_if<NodeUse>(&resource)) {
            const auto side = junctions.find(node->id);
            if (side != junctions.end()) {
                for (const auto index : side->second) sections[index].lateral.insert(id);
            }
        }
        const auto* use = std::get_if<SectionUse>(&resource);
        if (!use) continue;
        auto& section = sections.at(use->index);
        const bool direction = turn && turn->index == use->index ? turn->forward : use->forward;
        const auto [it, added] = section.rights.emplace(id, direction);
        if (!added && it->second != direction) section.inconsistent = true;
        if (occupied) review.memory.occupied[use->index][id] = use->forward;
    }
}

void Traffic::retain_tail(const std::string& id, const OccupiedArea& area) {
    // При смене исполнения или переходе на стоянку предыдущего ребра может уже не быть в новом пути.
    const auto retain = [&](std::size_t index, bool forward) {
        auto& section = sections.at(index);
        if (section.rights.contains(id) || !section.geometry.touches(area)) return;
        section.rights.emplace(id, forward);
        review.memory.occupied[index][id] = forward;
    };
    for (const auto& [index, owners] : request.state.flow.occupied) {
        const auto prior = owners.find(id);
        if (prior != owners.end() && index < sections.size()) retain(index, prior->second);
    }

    // Между двумя снимками робот мог пройти весь ранее выданный участок.
    const auto& history = request.state.reservations.robots;
    const auto previous = history.find(id);
    if (previous == history.end() || !previous->second.route) return;
    const auto& current = live.robots.at(id).route;
    if (current && current->execution.same_step(previous->second.route->execution)) return;
    for (const auto& claim : previous->second.committed) {
        if (!claim.space.area.overlaps(area)) continue;
        for (const auto& resource : claim.space.resources) {
            if (const auto* use = std::get_if<SectionUse>(&resource)) retain(use->index, use->forward);
        }
    }
}

void Traffic::collect_demand(const Participant& robot, std::size_t edge_index) {
    const auto& path = robot.execution;
    const auto& id = path.id.robot_id;
    // Очередь образуется у ближайшего входа. Далёкое продолжение не закрывает встречное движение.
    const auto& edge = path.edges[edge_index];
    const auto next = use(edge);
    auto& section = sections[next.index];
    if (section.rights.contains(id)) return;
    const CorridorEntry entry{id, path.id.order_id, path.id.step_id, edge_index + 1, edge};
    const auto& history = request.state.flow.waiting_since;
    const auto it = history.find(entry);
    const auto since = it == history.end() ? request.snapshot.now : it->second;
    section.demands.push_back({entry, next.forward, since, robot.priority()});
    review.memory.waiting_since.emplace(entry, since);
}

} // namespace traffic_planning_core::flow
