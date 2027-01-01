#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace fleet_control::planning {
namespace {

namespace mission = mission_planning_core;
namespace traffic = traffic_planning_core;
using movement::Hold;
using snapshots::Milliseconds;

traffic::MissionPriority traffic_priority(mission::MissionPriority priority) {
    switch (priority) {
    case mission::MissionPriority::Low: return traffic::MissionPriority::Low;
    case mission::MissionPriority::Normal: return traffic::MissionPriority::Normal;
    case mission::MissionPriority::High: return traffic::MissionPriority::High;
    case mission::MissionPriority::Critical: return traffic::MissionPriority::Critical;
    }
    std::unreachable(); // Приоритет проверен при назначении.
}

bool valid_approach(const traffic::TransportNetwork& graph, const std::string& robot_id,
                    const assignment::Binding& binding) {
    const auto pair = binding.destination();
    return pair && pair->robot_id == robot_id &&
           std::ranges::contains(graph.destinations(pair->target_id), pair->arrival_node_id);
}

std::optional<Hold> check_execution(const traffic::TransportNetwork& graph, const snapshots::ConfirmedMove& move,
                                    const mission::Candidate& pair) {
    const auto& path = move.issued;
    if (path.command_pending || path.pending_extension) return Hold::PendingCommand;
    if (move.mission_id != pair.mission_id) return Hold::Unreconciled;
    // Ищем продолжение только от границы уже выданного пути, даже если State ещё в начале.
    if (!path.base_end) {
        if (path.origin != pair.arrival_node_id) return {};
    } else {
        const auto edge = graph.edges.find(path.edges.at(path.base_end - 1));
        if (edge == graph.edges.end()) return Hold::Unreconciled;
        if (edge->second.edge.to != pair.arrival_node_id) return {};
    }
    if (graph.stations.contains(pair.target_id)) {
        const auto station = path.station_visits.find(path.base_end);
        if (station == path.station_visits.end() || station->second != pair.target_id) return Hold::InvalidApproach;
    }
    return Hold::CoveredByBase;
}

bool ready_to_start(const snapshots::Observation& seen, const snapshots::AssignmentAccess& access,
                    const assignment::Binding& binding, std::span<const mission::PairConstraint> constraints) {
    // Здесь проверяем исходный доступ. В очереди подбора робот уже помечен как ASSIGNED.
    const auto robot = snapshots::assignment_robot({seen, access}, true);
    return robot.availability == mission::Availability::Ready &&
           std::ranges::contains(robot.allowed_mission_types, binding.mission.type) &&
           std::ranges::none_of(constraints, [&](const auto& rule) {
               return rule.robot_id == robot.robot_id && rule.mission_id == binding.mission.mission_id;
           });
}

} // namespace

std::optional<movement::Hold> MapPlanningContext::Robot::movement_hold(const MapCalculation& work,
                                                                     Milliseconds timeout) const {
    const auto& seen = *history.latest();
    const auto& id = seen.state.robot.motion.robot_id;
    const auto& facts = seen.state.facts;
    const auto now = work.inputs.traffic.now;
    if (binding->source.environment != work.environment->id) return Hold::EnvironmentChanged;
    if (pending) return Hold::PendingCommand;
    if (binding_stopped || retired) return Hold::Stopped;
    if (settled && settled->rejected()) return Hold::Unreconciled;
    if (state_ahead() || (settled && settled->awaiting_progress)) return Hold::AwaitingProgress;
    if (load || awaiting_pick_state || !binding->cargo_confirmed(seen.state)) return Hold::PendingLoad;
    if (binding->expects_pick() && work.environment->profiles().at(seen.state.robot.motion.geometry->profile_id)
                                       .possible_loads.empty()) return Hold::PendingLoad;
    if (work.prior->unreconciled.contains(id) || work.prior->connection_losses.contains(id))
        return Hold::Unreconciled;
    if (now - seen.observed_at > timeout) return Hold::StaleState;
    if (facts.interrupted || facts.charging || facts.operating) return Hold::Unavailable;
    const auto& graph = work.environment->network();
    if (!valid_approach(graph, id, *binding)) return Hold::InvalidApproach;
    const auto horizon = binding->approach_window;
    if (horizon <= Milliseconds::zero() || now >= Milliseconds::max() - horizon) return Hold::InvalidWindow;

    const auto pair = *binding->destination();
    if (move) {
        if (!binding->matches(*move)) return Hold::Unreconciled;
        if (access.availability != mission::Availability::Ready &&
            access.availability != mission::Availability::Busy) return Hold::Unavailable;
        return check_execution(graph, *move, pair);
    }
    if (binding->step.index || binding->step.attempt != 1) return Hold::Unreconciled;
    if (!ready_to_start(seen, access, *binding, work.inputs.assignments.pair_constraints)) return Hold::Unavailable;
    if (facts.node_id == pair.arrival_node_id) return Hold::AtApproach;
    return {};
}

void MapPlanningContext::prepare_movements(MapCalculation& work, const snapshots::SnapshotContext& settings) const {
    const auto now = work.inputs.traffic.now;
    auto& requests = work.inputs.traffic.movements;
    std::vector<traffic::MovementRequest> starts;
    for (const auto& [id, robot] : robots_) {
        if (!robot.binding) continue;
        if (recovering(id) || robot.recovery_hold) {
            work.holds.emplace(id, Hold::Unreconciled);
            continue;
        }
        if (!may_move(*robot.binding)) {
            work.holds.emplace(id, Hold::Stopped);
            continue;
        }
        if (const auto hold = robot.movement_hold(work, settings.state_timeout)) {
            work.holds.emplace(id, *hold);
            continue;
        }

        const auto& binding = *robot.binding;
        const auto pair = *binding.destination();
        traffic::RoutingWindow window{now + binding.approach_window};
        if (!robot.move) {
            window.idle_surroundings.emplace();
            window.idle_position_tolerance_m = settings.idle_tolerance_m;
            window.start_position_tolerance_m = settings.start_position_tolerance_m;
        }
        auto& batch = robot.move ? requests : starts;
        batch.push_back({pair.mission_id, id, pair.target_id, std::move(window),
                         traffic_priority(binding.mission.priority), pair.arrival_node_id});
    }
    // Существующий прогноз за границей base не заменяет разрешение Control продолжать миссию.
    if (work.admission) {
        for (auto& path : work.inputs.traffic.executions) {
            const auto& id = path.id.robot_id;
            if (!robots_.at(id).binding || work.holds.contains(id))
                path.extension_access = traffic::ExtensionAccess::ProtectOnly;
        }
    }
    // Один общий поиск. Участники без заявки остаются в robots, executions и прежней защите.
    for (auto& start : starts) requests.push_back(std::move(start));
}

} // namespace fleet_control::planning
