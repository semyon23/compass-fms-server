#include "admission/Candidates.hpp"
#include "motion/Continuation.hpp"
#include "reservations/Resources.hpp"

#include <algorithm>

namespace traffic_planning_core::admission {

void Candidates::limit(const std::string& id, std::size_t end, FlowReason reason, std::optional<std::string> owner) {
    auto& ceiling = ceilings[id];
    if (ceiling.through && *ceiling.through <= end) return;
    ceiling = {plans.at(id).previous_end, end, reason, std::move(owner)};
}

namespace {

const WaitCycle* cycle_for(const WaitReport& waiting, const std::string& id) {
    const auto it = std::ranges::find_if(waiting.cycles, [&](const auto& cycle) {
        return std::ranges::binary_search(cycle.members, id);
    });
    return it == waiting.cycles.end() ? nullptr : &*it;
}

// Временное исполнение нужно только для общей проверки пути и условий выдачи.
// Оно не попадает в состояние, выдачу или идентификаторы исполнения Control.
ExecutionState departure(const PlanningSnapshot& snapshot, const MovementRequest& job,
                         const RobotState& robot, const StationaryObservation& parked) {
    ExecutionState path;
    path.id = {snapshot.id.environment, job.robot_id, job.request_id, job.request_id};
    path.origin = robot.node_id;
    path.observation = MotionObservation{path.id, parked.sequence, parked.observed_at, 0, path.origin, {},
                                         parked.position, 0., MotionStatus::Ready, true, true};
    path.max_observation_age = parked.max_age;
    path.position_tolerance_m = job.timing->idle_position_tolerance_m;
    path.start_position_tolerance_m = job.timing->start_position_tolerance_m;
    path.surroundings = job.timing->idle_surroundings;
    if (parked.station_id) path.station_visits.emplace(0, *parked.station_id);
    return path;
}

bool leads_to(const TransportNetwork& graph, const ExecutionState& path, const std::string& goal) {
    if (path.edges.size() == path.base_end) return false;
    const auto& destination = graph.edges.at(path.edges.back()).edge.to;
    const auto allowed = graph.destinations(goal);
    return std::ranges::find(allowed, destination) != allowed.end();
}

void keep_original(Candidates& batch, const MovementRequest& job, const GroupProposal& group,
                   const TransportNetwork& graph, const ExecutionState* path) {
    auto& plan = batch.plans.at(job.robot_id);
    plan.problem = group.failure.value_or(PlanningError::RouteBlocked);
    plan.reason = FlowReason::NoSchedule;
    for (const auto& clearance : group.clearances) {
        if (clearance.waiting.passage.robot_id != job.robot_id) continue;
        plan.blocker = clearance.blocker;
        // Диагностический маршрут без препятствия не используем. Проверяем только свой прежний подход.
        if (path && plan.problem == PlanningError::RouteBlocked && leads_to(graph, *path, job.goal_id) &&
            !graph.stations.contains(job.goal_id)) {
            std::erase_if(batch.snapshot.movements, [&](const auto& move) { return move.robot_id == job.robot_id; });
            plan.problem.reset();
            return;
        }
    }
    batch.limit(job.robot_id, plan.previous_end, plan.reason, plan.blocker);
}

ExecutionState* existing(PlanningSnapshot& snapshot, const std::string& id) {
    const auto it = std::ranges::find_if(snapshot.executions, [&](const auto& path) {
        return path.id.robot_id == id;
    });
    return it == snapshot.executions.end() ? nullptr : &*it;
}

void propose(Candidates& batch, const MovementRequest& job, const GroupProposal& group,
             const TransportNetwork& graph, const ReservationTable& live) {
    const auto& id = job.robot_id;
    auto& plan = batch.plans.at(id);
    plan.request_id = job.request_id;
    auto* path = existing(batch.snapshot, id);
    const auto route = group.routes.find(id);
    if (route == group.routes.end()) {
        keep_original(batch, job, group, graph, path);
        return;
    }
    const auto& after = route->second.route.edges;
    if (!path) {
        auto& robot = *std::ranges::find(batch.snapshot.robots, id, &RobotState::robot_id);
        plan.origin = robot.node_id;
        const auto& occupancy = live.robots.at(id).occupancy;
        if (after.empty()) return;
        if (!occupancy || !occupancy->confirmed || !occupancy->stationary) {
            plan.problem = PlanningError::InsufficientData;
            plan.reason = FlowReason::InsufficientData;
            return;
        }
        path = &batch.snapshot.executions.emplace_back(departure(batch.snapshot, job, robot, *occupancy->stationary));
        robot.stationary.reset();
    }
    const auto& records = live.robots.at(id);
    if (records.route && records.route->pending) {
        batch.limit(id, path->base_end, FlowReason::PendingCommand);
        return;
    }
    const auto end = path->base_end + after.size();
    // PBS завершает текущий шаг у цели. Явный обратный ход остаётся после неё.
    if (motion::returns_on_lane(graph, *path, end) &&
        std::equal(after.begin(), after.end(), path->edges.begin() + path->base_end)) {
        batch.limit(id, end, FlowReason::EndOfRoute);
    } else if (!motion::replace_suffix(*path, after)) {
        batch.limit(id, path->base_end, FlowReason::PlanChanged);
        return;
    }
    if (!after.empty() && graph.stations.contains(job.goal_id)) {
        const auto [it, added] = path->station_visits.emplace(end, job.goal_id);
        if (!added && it->second != job.goal_id) batch.limit(id, path->base_end, FlowReason::PlanChanged);
    }
}

void restrict_cycle(Candidates& batch, ExecutionState& path, const WaitCycle& cycle) {
    const auto& id = path.id.robot_id;
    auto& plan = batch.plans.at(id);
    plan.cycle = cycle.action;
    if (cycle.robot_id != id || cycle.edges.empty()) {
        batch.limit(id, path.base_end, FlowReason::WaitCycle);
        return;
    }
    batch.manoeuvres.emplace(id, path.base_end + cycle.edges.size());
    if (cycle.action == CycleAction::Advance) {
        batch.limit(id, path.base_end + cycle.edges.size(), FlowReason::WaitCycle);
        return;
    }
    if (!motion::replace_suffix(path, cycle.edges)) {
        batch.limit(id, path.base_end, FlowReason::WaitCycle);
        return;
    }
    // Для проверенного отхода полное расписание до цели может отсутствовать.
    batch.ceilings.erase(id);
    plan.problem.reset();
    plan.blocker.reset();
    std::erase_if(batch.snapshot.movements, [&](const auto& job) { return job.robot_id == id; });
}

void preserve_order(Candidates& batch, const PlanningResult& result) {
    std::vector<std::pair<std::string, const RouteSchedule*>> routes;
    for (const auto& group : result.proposals) {
        for (const auto& [id, route] : group.routes) {
            if (batch.manoeuvres.contains(id) && batch.plans.at(id).cycle != CycleAction::Advance) continue;
            routes.emplace_back(id, &*route.route.schedule);
        }
    }
    // Даже при непересекающихся прогнозах запоздавший лидер мог ещё не освободить проезд.
    for (const auto& [id, path] : routes) {
        for (const auto& step : path->reservations) {
            if (step.space.visit <= path->start_visit || !step.interval) continue;
            const auto prior = std::ranges::find_if(routes, [&](const auto& entry) {
                if (entry.first == id) return false;
                return std::ranges::any_of(entry.second->reservations, [&](const auto& before) {
                    return before.interval && before.interval->end && *before.interval->end <= step.interval->begin &&
                           reservations::intersects(step.space, before.space);
                });
            });
            if (prior == routes.end()) continue;
            batch.limit(id, step.space.visit - 1, FlowReason::PassageOrder, prior->first);
            break;
        }
    }
}

} // namespace

Candidates prepare(const PlanningRequest& request, const PlanningResult& assessment) {
    Candidates batch{request.snapshot};
    for (const auto& path : request.snapshot.executions) {
        const auto& id = path.id.robot_id;
        auto& plan = batch.plans[id];
        plan.robot_id = id;
        plan.execution = path.id;
        plan.origin = path.origin;
        plan.edges = path.edges;
        plan.previous_end = plan.base_end = path.base_end;
    }
    for (const auto& job : request.snapshot.movements) {
        batch.plans[job.robot_id].robot_id = job.robot_id;
        const auto group = std::ranges::find_if(assessment.proposals, [&](const auto& item) {
            return std::ranges::binary_search(item.members, job.robot_id);
        });
        propose(batch, job, *group, request.environment.network(), assessment.reservations);
    }
    for (auto& path : batch.snapshot.executions) {
        const auto& id = path.id.robot_id;
        if (const auto* cycle = cycle_for(assessment.waiting, id)) restrict_cycle(batch, path, *cycle);
        const auto maximum = request.admission->max_new_edges;
        if (maximum && *maximum < path.edges.size() - path.base_end) {
            batch.limit(id, path.base_end + *maximum, FlowReason::CommandLimit);
        }
    }
    preserve_order(batch, assessment);
    return batch;
}

} // namespace traffic_planning_core::admission
