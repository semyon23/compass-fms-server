#include "coordination/flow/BaseChecks.hpp"

#include <algorithm>

namespace traffic_planning_core::flow {

SectionAccess access_to(const Traffic& traffic, const std::string& id, std::size_t index) {
    const auto& section = traffic.sections[index];
    const auto& report = traffic.review.sections[index];
    const auto& limit = traffic.definition(index);
    const auto count = report.holders.size() + report.entries.size();
    const bool full = (limit.mode == TrafficMode::Exclusive && count) ||
                      (limit.max_robots && count >= *limit.max_robots);
    return {index, report.phase, report.forward, section.rights.contains(id),
            section.lateral.contains(id), !section.lateral.empty(), full};
}

namespace {

bool usable(const PlanningRequest& input, const BaseDependencies& table) {
    const auto& snapshot = input.snapshot;
    return input.admission->review_mode == BaseReviewMode::Selective &&
           input.state.last_applied == table.source && table.source.environment == snapshot.id.environment &&
           table.holds.size() == table.recorded && table.minimum_gap_m == snapshot.minimum_robot_gap_m &&
           table.conflict_zones == snapshot.conflict_zones && table.horizon == input.admission->horizon &&
           table.edge_limit == input.admission->max_new_edges;
}

bool same_progress(const PlanningState& prior, const Participant& robot) {
    const auto& sample = *robot.report.accepted;
    const auto& id = sample.execution.robot_id;
    const auto it = prior.observations.find(id);
    if (it == prior.observations.end()) return false;
    const auto& old = it->second;
    if (sample.extension_requested && sample.sequence > old.sequence) return false;
    if (sample.execution != old.execution || sample.visit != old.visit || sample.node_id != old.node_id ||
        sample.edge_id != old.edge_id || sample.position != old.position || sample.speed_mps != old.speed_mps ||
        sample.status != old.status) return false;

    const auto last = prior.reservations.robots.find(id);
    if (last == prior.reservations.robots.end()) return false;
    const auto& records = last->second;
    return records.occupancy && records.occupancy->confirmed &&
           records.occupancy->space == robot.records.occupancy->space && records.route == robot.records.route &&
           std::ranges::equal(records.planned, robot.records.planned, {}, &PlannedReservation::space,
                              &PlannedReservation::space);
}

std::optional<ReservationConflict> obstacle(const PlanningResult& result, const std::string& id) {
    const auto it = result.blockers.find(id);
    if (it == result.blockers.end()) return {};
    return it->second;
}

void watch_sections(BaseWatch& watch, const Traffic& traffic, const Participant& robot) {
    const auto& path = robot.execution;
    const auto& graph = traffic.request.environment.network();
    const auto add = [&](std::size_t index) {
        if (watch.sections.empty() || watch.sections.back().section != index) {
            watch.sections.push_back(access_to(traffic, path.id.robot_id, index));
        }
    };
    for (auto i = path.base_end; i < path.edges.size(); ++i) {
        if (watch.obstacle && watch.obstacle->requested_visit < i + 1) break;
        const auto& edge = path.edges[i];
        add(traffic.use(edge).index);
        const auto side = traffic.junctions.find(graph.edges.at(edge).edge.to);
        if (side != traffic.junctions.end()) {
            for (auto index : side->second) add(index);
        }
    }
}

} // namespace

BaseChecks::BaseChecks(const PlanningRequest& input, PlanningResult& result) : target_(result) {
    if (!input.admission) return;
    const auto& snapshot = input.snapshot;
    const auto& history = input.state.base_dependencies;
    if (history && usable(input, *history)) prior_ = &*history;
    if (input.admission->review_mode == BaseReviewMode::Selective) {
        result.base_dependencies = BaseDependencies{snapshot.id, input.admission->horizon,
            input.admission->max_new_edges, snapshot.minimum_robot_gap_m, snapshot.conflict_zones, {}};
    }
    for (const auto& job : snapshot.movements) checked(job.robot_id);
}

void BaseChecks::checked(const std::string& id) {
    target_.base_checks.insert(id);
}

const BaseWatch* BaseChecks::previous(const Traffic& traffic, const Participant& robot,
                                      const PlanningResult& result, const Trial& trial) const {
    if (!prior_ || robot.movement || robot.pending()) return nullptr;
    const auto& id = robot.execution.id.robot_id;
    const auto found = prior_->holds.find(id);
    if (found == prior_->holds.end()) return nullptr;
    const auto& watch = found->second;
    const auto& input = traffic.request;
    if ((watch.deadline && *watch.deadline <= input.snapshot.now) ||
        input.snapshot.recovery.contains(id) || input.state.connection_losses.contains(id) ||
        watch.limit.through != robot.execution.base_end || watch.limit.base_end != robot.execution.base_end ||
        watch.edges != robot.execution.edges || watch.review != robot.report.base_review ||
        watch.approach_end != robot.approach_end || watch.ready != robot.ready() ||
        watch.obstacle != obstacle(result, id) || watch.blocked_space != robot.report.blocked_space ||
        watch.incoming.has_value() != (robot.initial_incoming != nullptr) ||
        (robot.initial_incoming && watch.incoming != *robot.initial_incoming)) return nullptr;
    if (!same_progress(input.state, robot) ||
        !std::ranges::equal(watch.stops, robot.report.visits, {}, std::identity{}, &VisitForecast::stop)) return nullptr;
    for (const auto& access : watch.sections) {
        if (access.section >= traffic.sections.size() || access_to(traffic, id, access.section) != access) return nullptr;
    }
    return trial.affects_extension(robot) ? nullptr : &watch;
}

void BaseChecks::remember(const Traffic& traffic, const Participant& robot, const PlanningResult& result,
                          const Trial& trial, const FlowLimit& limit) {
    if (&target_ != &result || !target_.base_dependencies || robot.movement || robot.pending() ||
        limit.through != robot.execution.base_end || trial.affects_extension(robot)) return;
    const auto& id = robot.execution.id.robot_id;
    auto& table = *target_.base_dependencies;
    auto& watch = table.holds[id];
    watch.limit = limit;
    watch.edges = robot.execution.edges;
    if (robot.initial_incoming) watch.incoming = *robot.initial_incoming;
    watch.approach_end = robot.approach_end;
    watch.review = robot.report.base_review;
    watch.ready = robot.ready();
    watch.obstacle = obstacle(result, id);
    watch.blocked_space = robot.report.blocked_space;
    if (robot.report.review_at > result.now) watch.deadline = robot.report.review_at;
    for (const auto& visit : robot.report.visits) watch.stops.push_back(visit.stop);
    watch_sections(watch, traffic, robot);
    table.recorded = table.holds.size();
}

} // namespace traffic_planning_core::flow
