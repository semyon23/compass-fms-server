#include "planning/snapshots/BuildSnapshots.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <string_view>
#include <utility>

namespace fleet_control::planning::snapshots {
namespace {

namespace traffic = traffic_planning_core;
namespace mission = mission_planning_core;

bool nonnegative(double value) {
    return std::isfinite(value) && value >= 0.;
}

bool moving(const MotionFacts& facts) {
    return facts.driving || facts.speed_mps.value_or(0.) > 0. || facts.angular_speed.value_or(0.) != 0.;
}

std::optional<Issue> check_move(const traffic::PlanningEnvironment& environment, const LiveState& state,
                                const ConfirmedMove& move) {
    const auto& route = move.issued;
    const auto& facts = state.facts;
    if (route.id.environment != environment.id || route.id.robot_id != state.robot.motion.robot_id ||
        move.mission_id.empty() || move.mission_id != facts.mission_id || route.id.step_id.empty() ||
        route.id.order_id.empty() || route.id.order_id != facts.order_id || move.order_update != facts.order_update)
        return Issue::WrongExecution;

    if (facts.node_sequence % 2 != 0 || facts.node_sequence / 2 != move.confirmed_visit ||
        facts.node_id != move.confirmed_node)
        return Issue::WrongVisit;
    if (route.base_end > route.edges.size() || move.confirmed_visit > route.base_end) return Issue::OutsideBase;
    if (facts.idle && move.confirmed_visit != route.edges.size()) return Issue::WrongExecution;
    if (!nonnegative(route.stop_margin_m())) return Issue::InvalidState;

    const auto& graph = environment.network();
    if (!graph.nodes.contains(facts.node_id)) return Issue::WrongVisit;
    if (move.confirmed_visit == 0) {
        if (facts.node_id != route.origin) return Issue::WrongVisit;
    } else {
        const auto incoming = graph.edges.find(route.edges[move.confirmed_visit - 1]);
        if (incoming == graph.edges.end() || incoming->second.edge.to != facts.node_id) return Issue::WrongVisit;
    }
    if (facts.next_edge) {
        if (move.confirmed_visit == route.base_end) return Issue::OutsideBase;
        if (facts.next_edge->sequence != facts.node_sequence + 1 ||
            facts.next_edge->id != route.edges[move.confirmed_visit]) return Issue::WrongEdge;
    }
    if (move.waiting_for_release && (moving(facts) || move.confirmed_visit != route.base_end))
        return Issue::WrongExecution;
    return {};
}

traffic::MotionStatus motion_status(const MotionFacts& facts, bool on_edge) {
    if (facts.interrupted || facts.charging) return traffic::MotionStatus::Interrupted;
    if (moving(facts)) return traffic::MotionStatus::Moving;
    if (facts.operating && !on_edge) return traffic::MotionStatus::Operating;
    // Ожидание выдачи в подтверждённом конце base допускает продление. Остановка на ребре — нет.
    if (on_edge) return traffic::MotionStatus::Waiting;
    return traffic::MotionStatus::Ready;
}

std::expected<traffic::ExecutionState, Problem>
execution(const traffic::PlanningEnvironment& environment, const SnapshotContext& context,
          const RobotFrame& frame, traffic::RobotState& robot) {
    if (const auto issue = check_move(environment, frame.observation.state, *frame.move))
        return std::unexpected(Problem{*issue, robot.robot_id});
    const auto& seen = frame.observation;
    const auto& facts = seen.state.facts;
    const auto& move = *frame.move;
    auto route = move.issued;
    const auto visit = move.confirmed_visit;
    if (visit > 0) robot.incoming_edge_id = route.edges[visit - 1];

    // Список оставшихся рёбер сам по себе не подтверждает выезд из узла.
    const bool on_edge = !at_reported_node(environment, seen.state, route, visit);
    if (on_edge && !facts.next_edge) return std::unexpected(Problem{Issue::WrongEdge, robot.robot_id});

    route.max_observation_age = context.state_timeout;
    auto& sample = route.observation.emplace();
    sample.execution = route.id;
    sample.sequence = seen.sequence;
    sample.observed_at = seen.observed_at;
    sample.visit = visit;
    sample.node_id = facts.node_id;
    sample.position = facts.position;
    if (!route.position_tolerance_m && robot.geometry) sample.heading_rad = robot.geometry->heading_rad;
    if (on_edge) sample.edge_id = facts.next_edge->id;
    sample.speed_mps = facts.speed_mps;
    sample.connected = true;
    sample.localized = true;
    sample.status = motion_status(facts, on_edge);
    // Ядро проверяет срок и повтор по неизменным времени и номеру исходного State.
    sample.extension_requested = facts.extension_requested && sample.status != traffic::MotionStatus::Interrupted;
    return route;
}

} // namespace

// Между двумя расчётами может прийти несколько подтверждений одного шага.
bool continues(const ConfirmedMove& previous, const ConfirmedMove& next) {
    const auto& before = previous.issued;
    const auto& after = next.issued;
    if (!before.id.same_step(after.id) || before.id.revision > after.id.revision ||
        previous.mission_id != next.mission_id || previous.attempt != next.attempt ||
        previous.order_update > next.order_update ||
        previous.confirmed_visit > next.confirmed_visit || before.origin != after.origin ||
        before.position_tolerance_m != after.position_tolerance_m ||
        before.start_position_tolerance_m != after.start_position_tolerance_m ||
        before.base_end > after.base_end) return false;

    const bool rejected = before.pending_extension &&
                          before.pending_extension->command_id == after.rejected_extension_id;
    auto protected_end = before.base_end;
    if (!rejected && (before.command_pending || before.pending_extension)) {
        protected_end = before.pending_extension ? before.pending_extension->end_visit : before.edges.size();
        const bool still_pending = after.command_pending || after.pending_extension.has_value();
        if (after.base_end < protected_end &&
            (before.pending_extension != after.pending_extension || !still_pending)) return false;
    }
    return before.edges.size() >= protected_end && after.edges.size() >= protected_end &&
           std::equal(before.edges.begin(), before.edges.begin() + protected_end, after.edges.begin());
}

bool at_reported_node(const traffic::PlanningEnvironment& environment, const LiveState& state,
                      const traffic::ExecutionState& route, std::size_t visit) {
    const auto& nodes = environment.network().nodes;
    const auto node = nodes.find(state.facts.node_id);
    if (node == nodes.end()) return false;
    const auto& geometry = state.robot.motion.geometry;
    const auto& profiles = environment.profiles();
    const auto profile = geometry ? profiles.find(geometry->profile_id) : profiles.end();
    if (profile == profiles.end()) return false;
    return route.at_node(visit, node->second.point, state.facts.position, &profile->second, geometry->heading_rad);
}

bool confirms_boundary(const traffic::PlanningEnvironment& environment, const LiveState& state,
                       const ConfirmedMove& move) {
    if (check_move(environment, state, move)) return false;
    return (!move.waiting_for_release && state.facts.next_edge.has_value()) ||
           at_reported_node(environment, state, move.issued, move.confirmed_visit);
}

mission::RobotSnapshot assignment_robot(const RobotFrame& frame, bool fresh) {
    const auto& state = frame.observation.state;
    const auto& source = state.robot.assignment;
    const auto& facts = state.facts;
    auto robot = source.value_or(mission::RobotSnapshot{});
    robot.robot_id = state.robot.motion.robot_id;
    robot.start_node_id.reset();
    robot.allowed_mission_types.clear();
    if (!fresh || facts.interrupted || !source) {
        robot.availability = mission::Availability::Unavailable;
        if (!fresh) robot.unavailability_reason = "STALE_STATE";
        else if (facts.interrupted) robot.unavailability_reason = "INTERRUPTED";
        else robot.unavailability_reason = "UNKNOWN_LOAD";
    } else if (frame.pending_command || frame.move || facts.operating || !facts.mission_id.empty() || !frame.pending_loads.empty()) {
        robot.availability = mission::Availability::Busy;
        robot.unavailability_reason = "EXECUTING";
    } else if (facts.charging) {
        robot.availability = mission::Availability::Charging;
        robot.unavailability_reason = "CHARGING";
    } else {
        robot.availability = frame.access.availability;
        robot.unavailability_reason = frame.access.reason;
        if (robot.availability == mission::Availability::Ready) {
            robot.start_node_id = facts.node_id;
            robot.allowed_mission_types = frame.access.allowed;
            const auto critical = facts.charging_limits.critical_percent;
            if (critical && (!facts.charge_percent || *facts.charge_percent <= *critical)) {
                std::erase_if(robot.allowed_mission_types, [](auto type) { return type != mission::MissionType::Charging; });
                robot.unavailability_reason = facts.charge_percent ? "CRITICAL_BATTERY" : "UNKNOWN_BATTERY";
            }
        }
    }
    return robot;
}

namespace {

std::expected<void, Problem> append_robot(const traffic::PlanningEnvironment& environment,
                                         const SnapshotContext& context, const RobotFrame& frame,
                                         PlanningSnapshots& output) {
    const auto& seen = frame.observation;
    const auto& facts = seen.state.facts;
    auto robot = seen.state.robot.motion;
    const auto fail = [&](Issue issue) { return std::unexpected(Problem{issue, robot.robot_id}); };
    if (seen.state.stamp.session.dispatch_instance != context.dispatch_instance) return fail(Issue::WrongSession);
    const auto& candidate = seen.state.robot.assignment;
    if (robot.robot_id.empty() || (candidate && candidate->robot_id != robot.robot_id)) return fail(Issue::WrongRobot);
    if (!seen.state.valid_reading()) return fail(Issue::InvalidState);
    if (seen.observed_at < Milliseconds::zero() || seen.observed_at > context.clock.elapsed || !seen.sequence)
        return fail(Issue::InvalidTime);
    if (facts.map_id != environment.id.map_id) return fail(Issue::WrongMap);
    if (!environment.profiles().contains(robot.geometry->profile_id)) return fail(Issue::WrongProfile);
    const auto node = environment.network().nodes.find(facts.node_id);
    if (node == environment.network().nodes.end()) return fail(Issue::UnknownNode);

    robot.node_id = facts.node_id;
    if (frame.arrival_edge) robot.incoming_edge_id = frame.arrival_edge;
    robot.geometry->pending_loads = frame.pending_loads;
    if (frame.pending_speed_limit_mps) {
        if (!nonnegative(*frame.pending_speed_limit_mps) || *frame.pending_speed_limit_mps == 0.)
            return fail(Issue::InvalidState);
        robot.load_speed_limit_mps = std::min(*frame.pending_speed_limit_mps,
                                             robot.load_speed_limit_mps.value_or(robot.max_speed_mps));
    }
    if (frame.pending_command) {
        // Пока неизвестен исход, сохраняем прежнюю защиту. Не подтверждаем ни остановку, ни новую base.
        robot.stationary.reset();
    } else if (frame.move) {
        robot.stationary.reset();
        auto active = execution(environment, context, frame, robot);
        if (!active) return std::unexpected(active.error());
        output.traffic.executions.push_back(std::move(*active));
    } else {
        const bool at_work = facts.operating && !facts.mission_id.empty();
        const auto& point = node->second.point;
        const auto radius = context.start_position_tolerance_m.value_or(context.idle_tolerance_m.value_or(0.));
        if (moving(facts) || (!facts.idle && !at_work) || facts.route_pending || facts.next_edge ||
            !point.start_tolerance(radius).contains(point.position, facts.position))
            return fail(Issue::UnverifiedStop);
        robot.stationary = traffic::StationaryObservation{seen.sequence, seen.observed_at, context.state_timeout,
                                                         facts.position, frame.station_id};
    }
    const bool fresh = context.clock.elapsed - seen.observed_at <= context.state_timeout;
    output.assignments.robots.push_back(assignment_robot(frame, fresh));
    output.traffic.robots.push_back(std::move(robot));
    return {};
}

} // namespace

std::expected<PlanningSnapshots, Problem>
build_snapshots(const traffic::PlanningEnvironment& environment, const SnapshotContext& context,
                std::span<const RobotFrame> robots, MissionQueue queue) {
    if (context.dispatch_instance.empty()) return std::unexpected(Problem{Issue::WrongSession, {}});
    if (context.state_timeout <= Milliseconds::zero() || context.clock.elapsed < Milliseconds::zero())
        return std::unexpected(Problem{Issue::InvalidTime, {}});
    if (!nonnegative(context.minimum_robot_gap_m) || !nonnegative(context.idle_tolerance_m.value_or(0.)) ||
        (context.start_position_tolerance_m && !nonnegative(*context.start_position_tolerance_m)))
        return std::unexpected(Problem{Issue::InvalidState, {}});

    PlanningSnapshots result;
    result.traffic.id = {environment.id, context.sequence};
    result.traffic.now = context.clock.elapsed;
    result.traffic.minimum_robot_gap_m = context.minimum_robot_gap_m;
    result.assignments.id = {environment.id.map_id, environment.id.map_version, context.sequence};
    result.assignments.calculation_time = context.clock.wall;
    result.assignments.missions = std::move(queue.missions);
    result.assignments.pair_constraints = std::move(queue.constraints);
    result.assignments.robots.reserve(robots.size());
    result.traffic.robots.reserve(robots.size());
    std::set<std::string_view> ids;
    for (const auto& frame : robots) {
        const auto& id = frame.observation.state.robot.motion.robot_id;
        if (!ids.insert(id).second) return std::unexpected(Problem{Issue::DuplicateRobot, id});
        if (auto added = append_robot(environment, context, frame, result); !added)
            return std::unexpected(added.error());
        auto& candidate = result.assignments.robots.back();
        if (candidate.availability == mission::Availability::Ready && queue.busy_robots.contains(id)) {
            candidate.availability = mission::Availability::Busy;
            candidate.unavailability_reason = "ASSIGNED";
            candidate.allowed_mission_types.clear();
            candidate.start_node_id.reset();
        }
    }
    return result;
}

} // namespace fleet_control::planning::snapshots
