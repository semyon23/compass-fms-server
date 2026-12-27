#include "traffic/admission/ProposalCheck.hpp"

#include <algorithm>
#include <set>

namespace traffic {
using Issue = ProposalIssue;

std::optional<ProposalIssue> ProposalCheck::inspect(
    std::span<const BaseProposal> proposals, std::span<const ParkingContinuation> paths,
    std::span<const RequiredDeparture> exits) const {
    std::set<std::string_view> robots;
    for (const auto& occupant : fleet)
        if (occupant.robot.empty() || !robots.insert(occupant.robot).second)
            return Issue{Issue::Invalid, occupant.robot};

    std::vector<ProtectedRoute> additions;
    additions.reserve(proposals.size());
    for (const auto& [route, checked] : proposals) {
        if (checked != version) return Issue{Issue::Stale, route.robot};
        const auto old = held.find(route.robot);
        if (old == held.end() || route.edges.size() <= old->second.edges.size())
            return Issue{Issue::Invalid, route.robot};
        additions.push_back(route);
    }

    // JointBase проверяет старые префиксы, геометрию и обязательные выезды
    // на временной копии. В том числе учитывает команды, ожидающие State.
    if (const auto issue = joint_base_issue(graph, router, fleet, held, additions, exits)) {
        if (issue->kind == JointBaseIssue::Conflict) return conflict(additions, issue->robot);
        if (issue->kind == JointBaseIssue::Invalid) return Issue{Issue::Invalid, issue->robot};
        const auto exit = std::ranges::find_if(exits, [&](const auto& e) { return e.next.robot == issue->robot; });
        return Issue{Issue::Departure, issue->robot, {}, graph.nodes.at(exit->next.nodes.front()).id};
    }
    return check_stops(additions, paths);
}

ProposalIssue ProposalCheck::conflict(std::span<const ProtectedRoute> additions,
                                      const std::string& robot) const {
    // Только при отказе уточняем первый занятый ресурс в порядке предложений.
    // Изменять путь и предлагать объезд при этой проверке нельзя.
    std::vector<ProtectedRoute> routes;
    for (const auto& [id, route] : held)
        if (route.map == graph.map_id) routes.push_back(route);
    for (const auto& route : additions) {
        const auto gate = FixedRouteGate{}.plan_extension(graph, fleet, routes, route, [](auto) { return false; });
        if (!gate.granted || gate.released_nodes != route.nodes.size()) {
            const auto i = gate.free_nodes;
            std::string resource;
            if (i && i < route.nodes.size()) {
                const bool lane = gate.block == GateResult::Block::Lane || gate.block == GateResult::Block::Footprint;
                resource = lane ? graph.edges[route.edges[i - 1]].id : graph.nodes[route.nodes[i]].id;
            }
            return {Issue::Occupied, route.robot, gate.blocking_robot, resource};
        }
        *std::ranges::find(routes, route.robot, &ProtectedRoute::robot) = route;
    }
    return {Issue::Occupied, robot};
}

std::optional<ProposalIssue> ProposalCheck::check_stops(
    std::span<const ProtectedRoute> additions, std::span<const ParkingContinuation> paths) const {
    if (paths.empty()) return {};
    std::map<std::string_view, const ProtectedRoute*> projected;
    for (const auto& [id, route] : held)
        if (route.map == graph.map_id) projected.emplace(id, &route);
    std::set<std::string_view> changed;
    for (const auto& route : additions) {
        projected.at(route.robot) = &route;
        changed.insert(route.robot);
    }

    std::vector<std::uint32_t> parked;
    for (const auto& o : fleet)
        if (o.map == graph.map_id && o.stationary && !o.has_mission)
            if (auto node = graph.find_node(o.node)) parked.push_back(*node);
    for (const auto& [id, base] : projected)
        if (base->terminal_parking) parked.push_back(base->nodes.back());

    for (const auto& path : paths) {
        const auto origin = projected.find(path.robot);
        if (origin == projected.end() || origin->second->nodes.back() != path.from ||
            path.goal >= graph.nodes.size() || origin->second->terminal_parking)
            return Issue{Issue::Invalid, std::string(path.robot)};
        // Перепроверяем и более раннюю остановку. Новая выдача соседа
        // могла изменить место, из которого ему теперь понадобится выезд.
        for (const auto& [id, base] : projected) {
            // Прежний спор двух других роботов не вызван этой выдачей.
            if (id == path.robot || (!changed.contains(id) && !changed.contains(path.robot))) continue;
            const auto stop = base->nodes.back();
            std::vector<std::uint32_t> others;
            if (base->terminal_parking) {
                others = parked;
                std::erase(others, stop);
            }
            const auto& occupied = base->terminal_parking ? others : parked;
            if (parking_blocks_exit(router, stop, occupied, std::span(&path, 1)))
                return Issue{Issue::Continuation, std::string(path.robot), std::string(id), graph.nodes[stop].id};
        }
    }
    return {};
}

} // namespace traffic
