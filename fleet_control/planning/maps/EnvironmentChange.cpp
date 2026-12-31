#include "EnvironmentChange.hpp"

#include <algorithm>
#include <set>

namespace fleet_control::planning::change {
namespace {

namespace traffic = traffic_planning_core;
using Network = traffic::TransportNetwork;

bool same_node(const Network& before, const Network& after, const std::string& id) {
    const auto old = before.nodes.find(id);
    const auto next = after.nodes.find(id);
    if (old == before.nodes.end() || next == after.nodes.end()) return false;
    const auto& a = old->second;
    const auto& b = next->second;
    return a.point == b.point && a.allows_stop() == b.allows_stop() &&
           a.junction == b.junction && b.minimum_gap_m >= a.minimum_gap_m;
}

bool same_station(const Network& before, const Network& after, const std::string& id) {
    const auto a = before.stations.find(id);
    const auto b = after.stations.find(id);
    return a != before.stations.end() && b != after.stations.end() && a->second == b->second;
}

// Сравниваем состав участков по физическим проездам. Нумерация зависит от остальных дорог карты.
std::vector<const traffic::TrafficSection*> sections_by_lane(const Network& network) {
    std::vector<const traffic::TrafficSection*> result(network.lanes.size());
    for (const auto& section : network.sections) {
        for (const auto& part : section.lanes) result[part.lane] = &section;
    }
    return result;
}

bool same_section(const Network& before, const traffic::TrafficSection& a,
                  const Network& after, const traffic::TrafficSection& b) {
    if (a.id != b.id || a.mode != b.mode || a.max_robots != b.max_robots ||
        b.minimum_gap_m < a.minimum_gap_m) return false;
    return std::ranges::equal(a.lanes, b.lanes, [&](const auto& left, const auto& right) {
        const auto& x = before.lanes[left.lane];
        const auto& y = after.lanes[right.lane];
        return left.forward == right.forward && x.from == y.from && x.to == y.to && x.edges == y.edges;
    });
}

MapResult<> check_sections(const Network& before, const Network& after,
                           const std::vector<traffic::ExecutionState>& executions) {
    if (executions.empty()) return {};
    const auto old = sections_by_lane(before);
    const auto next = sections_by_lane(after);
    std::set<const traffic::TrafficSection*> checked;
    for (const auto& move : executions) {
        for (std::size_t i = 0; i < move.base_end; ++i) {
            const auto& edge = move.edges[i];
            const auto* a = old[before.edges.at(edge).lane];
            const auto* b = next[after.edges.at(edge).lane];
            if (!a || !b || (checked.insert(a).second && !same_section(before, *a, after, *b)))
                return std::unexpected(PlanningFailure{MapFailure::IncompatibleRoute, move.id.robot_id});
        }
    }
    return {};
}

bool same_path(const Network& before, const Network& after, const traffic::ExecutionState& move) {
    if (!same_node(before, after, move.origin)) return false;
    for (const auto& id : move.edges) {
        const auto old = before.edges.find(id);
        const auto next = after.edges.find(id);
        if (old == before.edges.end() || next == after.edges.end()) return false;
        const auto& a = old->second;
        const auto& b = next->second;
        if (a.edge != b.edge || a.zone_speed_limit != b.zone_speed_limit ||
            a.next_in_transit != b.next_in_transit || !same_node(before, after, a.edge.to)) return false;
    }
    for (const auto& [visit, station] : move.station_visits) {
        if (!same_station(before, after, station)) return false;
    }
    return true;
}

bool confirmed(const traffic::RobotReservations& record) {
    return !record.unbounded && record.occupancy && record.occupancy->confirmed;
}

bool has_pending_command(const traffic::RobotReservations& record) {
    return (record.route && record.route->pending) ||
           std::ranges::any_of(record.committed, [](const auto& claim) { return claim.pending_command.has_value(); });
}

bool covers(const traffic::ReservationSpace& old, const traffic::ReservationSpace& next) {
    // Номера полос и секций локальны для сети. Геометрия и зазор проверяются в физических единицах.
    return old.visit == next.visit && old.area == next.area && next.minimum_gap_m >= old.minimum_gap_m;
}

bool keeps_protection(const traffic::RobotReservations& old, const traffic::RobotReservations& next) {
    if (!old.route) return !next.route && old.committed.empty();
    if (!next.route || old.route->edges != next.route->edges || old.route->base_end != next.route->base_end ||
        old.route->stations != next.route->stations || old.route->origin != next.route->origin) return false;
    auto rebound = old.route->execution;
    rebound.environment = next.route->execution.environment;
    if (rebound != next.route->execution ||
        !covers(old.occupancy->space, next.occupancy->space)) return false;
    return std::ranges::equal(old.committed, next.committed, [](const auto& a, const auto& b) {
        return covers(a.space, b.space);
    });
}

} // namespace

MapResult<> compatible(const traffic::PlanningEnvironment& active, const traffic::PlanningEnvironment& candidate,
                       const traffic::PlanningState& prior, const traffic::PlanningSnapshot& snapshot) {
    if (!prior.unreconciled.empty() || !prior.connection_losses.empty() || !snapshot.retired.empty())
        return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection});
    for (const auto& [id, record] : prior.reservations.robots) {
        if (has_pending_command(record)) return std::unexpected(PlanningFailure{MapFailure::PendingCommand, id});
        if (!confirmed(record)) return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection, id});
    }
    const auto& before = active.network();
    const auto& after = candidate.network();
    for (const auto& robot : snapshot.robots) {
        if (!robot.stationary) continue;
        const auto& station = robot.stationary->station_id;
        if (!same_node(before, after, robot.node_id) || (station && !same_station(before, after, *station)))
            return std::unexpected(PlanningFailure{MapFailure::IncompatibleRoute, robot.robot_id});
    }
    for (const auto& move : snapshot.executions) {
        const auto& id = move.id.robot_id;
        if (move.command_pending || move.pending_extension)
            return std::unexpected(PlanningFailure{MapFailure::PendingCommand, id});
        const auto old = prior.reservations.robots.find(id);
        if (old == prior.reservations.robots.end() || !old->second.route)
            return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection, id});
        if (!same_path(before, after, move))
            return std::unexpected(PlanningFailure{MapFailure::IncompatibleRoute, id});
    }
    return check_sections(before, after, snapshot.executions);
}

MapResult<> verify(const traffic::PlanningState& prior, const traffic::PlanningResult& rebuilt) {
    const auto& table = rebuilt.reservations;
    for (const auto& [id, old] : prior.reservations.robots) {
        const auto it = table.robots.find(id);
        if (it == table.robots.end() || !confirmed(it->second) || !keeps_protection(old, it->second))
            return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection, id});
    }
    for (const auto& [id, record] : table.robots) {
        if (!confirmed(record) || has_pending_command(record))
            return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection, id});
    }
    return check_conflicts(table);
}

MapResult<> check_conflicts(const traffic::ReservationTable& table) {
    for (const auto& [id, record] : table.robots) {
        if (record.unbounded || !record.occupancy)
            return std::unexpected(PlanningFailure{MapFailure::UnverifiedProtection, id});
        if (table.blocker(id, record.occupancy->space))
            return std::unexpected(PlanningFailure{MapFailure::ConflictingProtection, id});
        for (const auto& claim : record.committed) {
            if (table.blocker(id, claim.space))
                return std::unexpected(PlanningFailure{MapFailure::ConflictingProtection, id});
        }
    }
    return {};
}

} // namespace fleet_control::planning::change
