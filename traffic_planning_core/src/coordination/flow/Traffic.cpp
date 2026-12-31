#include "coordination/flow/Traffic.hpp"

#include <algorithm>

namespace traffic_planning_core::flow {

bool conflict_zone(const ReservationSpace& space) {
    return std::ranges::any_of(space.resources, [](const auto& use) {
        return std::holds_alternative<ConflictZoneUse>(use);
    });
}

bool Participant::can_hold(const ReservationSpace& space) const {
    const auto& visits = report.visits;
    return visits.at(space.visit - visits.front().visit).stop == StopReason::Candidate && !conflict_zone(space);
}

motion::Turn Participant::turn_at(const TransportNetwork& graph, std::size_t edge) const {
    const auto* incoming = edge ? &execution.edges[edge - 1] : initial_incoming;
    return motion::turn(graph, incoming, graph.edges.at(execution.edges[edge]));
}

bool Participant::stopped_at(std::size_t edge) const {
    return report.accepted && report.accepted->visit == edge && !report.accepted->edge_id &&
           report.accepted->speed_mps == 0.;
}

bool Participant::can_take(const TransportNetwork& graph, std::size_t edge) const {
    const auto turn = turn_at(graph, edge);
    return turn == motion::Turn::Through || (turn == motion::Turn::Return && stopped_at(edge));
}

bool Participant::pending() const {
    return execution.command_pending || (records.route && records.route->pending);
}

bool Participant::ready() const {
    if (execution.extension_access != ExtensionAccess::Allowed) return false;
    if (report.base_needs_review || !report.accepted || pending() || records.unbounded) return false;
    const auto status = report.accepted->status;
    if (status != MotionStatus::Ready && status != MotionStatus::Moving) return false;
    return std::ranges::none_of(execution.operations, [&](const auto& op) { return op.visit <= execution.base_end; });
}

bool Participant::must_clear_junction() const {
    const auto& visits = report.visits;
    return visits.at(execution.base_end - visits.front().visit).stop == StopReason::Junction;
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
    orient_returns();
    for (auto& [id, robot] : robots) collect_requests(robot, result);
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
    const auto& executions = request.snapshot.executions;
    for (std::size_t i = 0; i < executions.size(); ++i) {
        const auto& id = executions[i].id.robot_id;
        robots.emplace(id, Participant{executions[i], result.motion[i], live.robots.at(id)});
    }
    for (const auto& state : request.snapshot.robots) {
        const auto it = robots.find(state.robot_id);
        if (it == robots.end()) continue;
        it->second.revision = state.revision;
        if (state.incoming_edge_id) it->second.initial_incoming = &*state.incoming_edge_id;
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

SectionUse Traffic::use(const std::string& edge) const {
    return resources_.section(request.environment.network().edges.at(edge));
}

const TrafficSection& Traffic::definition(std::size_t index) const {
    return request.environment.network().sections.at(index);
}

std::optional<SectionUse> Traffic::issued_return(const std::string& id) const {
    const auto it = robots.find(id);
    if (it == robots.end() || !it->second.report.accepted) return {};
    const auto& robot = it->second;
    const auto visit = robot.report.accepted->visit;
    if (visit >= robot.execution.base_end ||
        robot.turn_at(request.environment.network(), visit) != motion::Turn::Return) return {};
    return use(robot.execution.edges[visit]);
}

void Traffic::orient_returns() {
    // Собственный хвост не мешает выезду обратно. Чужое право на проезд сохраняет направление.
    for (const auto& [id, robot] : robots) {
        const auto end = robot.execution.base_end;
        if (end == robot.execution.edges.size() || !robot.stopped_at(end) || !robot.ready() ||
            !robot.follows_route(end) || robot.scheduled_wait(end) ||
            robot.turn_at(request.environment.network(), end) != motion::Turn::Return) continue;
        const auto next = use(robot.execution.edges[end]);
        auto& section = sections.at(next.index);
        if (section.rights.size() != 1 || !section.rights.contains(id)) continue;
        if (std::ranges::any_of(section.lateral, [&](const auto& other) { return other != id; })) continue;
        section.rights.at(id) = next.forward;
    }
}

void Traffic::collect_rights(const std::string& id, const ReservationSpace& space, bool occupied) {
    // У одного робота хвост на входном ребре и начало возврата занимают тот же проезд.
    const auto turn = occupied ? issued_return(id) : std::nullopt;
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

} // namespace traffic_planning_core::flow
