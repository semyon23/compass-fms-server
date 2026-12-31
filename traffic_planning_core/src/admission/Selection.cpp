#include "admission/Selection.hpp"
#include "reservations/Resources.hpp"

#include <algorithm>

namespace traffic_planning_core::admission {
namespace {

Decision held(const RobotPlan& plan) {
    if (plan.reason == FlowReason::PendingCommand || plan.cycle == CycleAction::AwaitConfirmation) return Decision::Wait;
    if (plan.cycle == CycleAction::NeedsControl) return Decision::Blocked;
    if (plan.cycle == CycleAction::InsufficientData || plan.reason == FlowReason::InsufficientData ||
        plan.problem == PlanningError::InsufficientData) return Decision::InsufficientData;
    if (plan.reason == FlowReason::UnsafeBase || plan.reason == FlowReason::InconsistentFlow) return Decision::Blocked;
    if (plan.cycle == CycleAction::SearchLimitReached || plan.problem == PlanningError::SearchLimitReached) {
        return Decision::SearchLimitReached;
    }
    if (plan.problem == PlanningError::NoRoute || plan.problem == PlanningError::DestinationForbidden) {
        return Decision::NoRoute;
    }
    if (plan.problem) return Decision::Blocked;
    if (plan.reason == FlowReason::EndOfRoute || plan.reason == FlowReason::BaseSufficient) return Decision::Keep;
    return Decision::Wait;
}

const VisitForecast* forecast(const MotionAssessment& report, std::size_t end) {
    if (report.visits.empty() || end < report.visits.front().visit || end > report.visits.back().visit) return nullptr;
    return &report.visits.at(end - report.visits.front().visit);
}

RobotPlan propose(const Review& review, const reservations::Resources& resources,
                  std::size_t index, RobotPlan plan) {
    const auto& input = review.input;
    const auto& path = input.snapshot.executions[index];
    const auto& report = review.trial.motion[index];
    const auto& limit = review.trial.flow.limits.at(plan.robot_id);
    plan.reason = limit.reason;
    if (limit.blocker) plan.blocker = limit.blocker;
    plan.review_at = report.review_at.value_or(input.snapshot.now);
    const auto end = limit.through.value_or(path.base_end);
    const auto* visit = forecast(report, end);
    if (visit) {
        plan.stop = visit->stop;
        plan.distance_m = visit->distance_m;
        plan.arrival_at = visit->arrival_at;
    }
    if (!limit.through) {
        plan.decision = limit.reason == FlowReason::InsufficientData ? Decision::InsufficientData : Decision::Blocked;
        plan.review_at = input.snapshot.now;
        return plan;
    }
    if (end == path.base_end) {
        plan.decision = held(plan);
        return plan;
    }

    const auto& accepted = *report.accepted;
    const auto& geometry = review.estimates[index].path;
    const auto& graph = input.environment.network();
    const auto& robot = *std::ranges::find(input.snapshot.robots, plan.robot_id, &RobotState::robot_id);
    plan.review_at = motion::review_time({graph, path, robot, input.snapshot.now}, accepted, visit->distance_m,
                                         input.admission->horizon);
    plan.return_exit = reservations::return_after(input, path, geometry, accepted.visit, end);
    for (auto edge = path.base_end; edge < end; ++edge) {
        const auto& leg = geometry.legs.at(edge - accepted.visit);
        plan.speed_limits_mps.push_back(leg.speed_mps);
        plan.required.push_back(resources.lane(path, edge, *leg.swept));
        plan.required.push_back(resources.node(path, edge + 1, *leg.at_end));
    }
    // При обычном продлении Dispatch меняет только released_nodes. Скорости нужны уже в horizon.
    for (auto edge = end; edge < path.edges.size(); ++edge)
        plan.horizon_speed_limits_mps.push_back(geometry.legs.at(edge - accepted.visit).speed_mps);
    // Крайняя поза удерживает и те ресурсы за опорной точкой, которых касается хвост.
    auto stopped = accepted;
    stopped.visit = end;
    stopped.edge_id.reset();
    plan.required.back() = resources.current(path, stopped, plan.required.back().area);
    const bool changed = plan.edges.size() > path.base_end && plan.edges != path.edges;
    plan.decision = changed ? Decision::Reroute : Decision::Extend;
    if (!plan.execution) plan.decision = Decision::Start;
    plan.edges = path.edges;
    plan.base_end = end;
    plan.stations.insert(path.station_visits.begin(), path.station_visits.upper_bound(end));
    return plan;
}

bool obstructs(const RequiredExit& exit, const ReservationSpace& space) {
    return exit.area.overlaps(space.area, std::max(exit.minimum_gap_m, space.minimum_gap_m));
}

std::optional<std::string> obstructed_return(const RequiredExit& exit, const ReservationTable& live) {
    for (const auto& [id, records] : live.robots) {
        if (id == exit.robot_id) continue;
        if (records.occupancy && obstructs(exit, records.occupancy->space)) return id;
        for (const auto& right : records.committed) {
            if (obstructs(exit, right.space)) return id;
        }
    }
    return {};
}

bool keep_exits(const ReservationTable& live, const std::map<std::string, RobotPlan, std::less<>>& plans,
                Candidates& batch) {
    for (const auto& [owner, plan] : plans) {
        if (!plan.return_exit) continue;
        if (const auto blocker = obstructed_return(*plan.return_exit, live)) {
            batch.limit(owner, plan.base_end - 1, FlowReason::RequiredExit, blocker);
            return false;
        }
        for (const auto& [id, other] : plans) {
            if (id == owner || other.required.empty()) continue;
            if (obstructs(*plan.return_exit, other.required.back())) {
                batch.limit(id, other.base_end - 1, FlowReason::RequiredExit, owner);
                return false;
            }
        }
    }
    return true;
}

} // namespace

bool verify(const Review& review, Candidates& batch) {
    const auto& snapshot = review.input.snapshot;
    const reservations::Resources resources(review.input.environment.network(), snapshot);
    auto plans = batch.plans;
    std::vector<SpaceRequest> rights;
    for (std::size_t i = 0; i < snapshot.executions.size(); ++i) {
        const auto& id = snapshot.executions[i].id.robot_id;
        auto& plan = plans.at(id);
        const auto move = batch.manoeuvres.find(id);
        const auto& limit = review.trial.flow.limits.at(id);
        if (move != batch.manoeuvres.end() && limit.through && *limit.through > plan.previous_end &&
            *limit.through < move->second) {
            // Лишь полная проверенная уступка освобождает проезд для другого участника.
            batch.limit(id, plan.previous_end, limit.reason, limit.blocker);
            return false;
        }
        plan = propose(review, resources, i, std::move(plan));
    }
    if (!keep_exits(review.live, plans, batch)) return false;
    for (const auto& [id, plan] : plans) {
        for (const auto& space : plan.required) rights.push_back({id, space});
    }
    // Проверяем объединение новых прав поверх исходных. Любое подмножество только убирает требования.
    if (const auto blocked = reservations::first_conflict(review.live, rights)) {
        const auto& item = rights[blocked->index];
        const auto reason = blocked->conflict.spacing_only ? FlowReason::Spacing : FlowReason::Occupied;
        batch.limit(item.robot_id, item.space.visit - 1, reason, blocked->conflict.owner);
        return false;
    }
    batch.plans = std::move(plans);
    return true;
}

std::vector<RobotPlan> decisions(Candidates batch, Milliseconds now) {
    std::vector<RobotPlan> result;
    for (auto& [id, plan] : batch.plans) {
        if (!plan.review_at) {
            plan.review_at = now;
            plan.decision = held(plan);
        }
        result.push_back(std::move(plan));
    }
    return result;
}

} // namespace traffic_planning_core::admission
