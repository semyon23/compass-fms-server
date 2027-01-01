#include "planning/MapPlanningContext.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace fleet_control::planning {
namespace {

namespace traffic = traffic_planning_core;

bool pending(const traffic::ExecutionState& move) {
    return move.command_pending || move.pending_extension.has_value();
}

bool stopped_on_route(const traffic::TransportNetwork& graph, const traffic::ExecutionState& route,
                      const snapshots::MotionFacts& facts) {
    if (!facts.idle || facts.driving || facts.route_pending || facts.next_edge || facts.operating ||
        facts.interrupted || facts.speed_mps.value_or(0.) != 0. || facts.angular_speed.value_or(0.) != 0.)
        return false;
    if (facts.node_sequence % 2 != 0 || facts.order_id != route.id.order_id) return false;
    const auto visit = facts.node_sequence / 2;
    if (visit > route.base_end) return false;
    if (!visit) return facts.node_id == route.origin;
    const auto edge = graph.edges.find(route.edges[visit - 1]);
    return edge != graph.edges.end() && edge->second.edge.to == facts.node_id;
}

} // namespace

bool MapPlanningContext::Robot::state_ahead() const {
    if (!move || pending || (settled ? !settled->accepted() : !binding)) return false;
    const auto& facts = history.latest()->state.facts;
    return facts.node_sequence / 2 > move->confirmed_visit;
}

snapshots::RobotFrame MapPlanningContext::Robot::frame() const {
    snapshots::RobotFrame result{*history.latest(), access, move, station_id};
    result.pending_command = pending.has_value();
    if (state_ahead()) {
        // Для геометрии берём текущий State. Сборщик снимка проверит заказ, индекс, узел и ребро.
        // Выдача для этого робота остаётся закрытой до совпадения с прогрессом Dispatch.
        const auto& facts = result.observation.state.facts;
        result.move->confirmed_visit = facts.node_sequence / 2;
        result.move->confirmed_node = facts.node_id;
        result.move->waiting_for_release = false;
    }
    if (binding) result.access = {mission_planning_core::Availability::Busy, "ASSIGNED", {}};
    if (!load) return result;
    result.pending_loads = load->previous;
    result.pending_loads.insert(result.pending_loads.end(), load->expected.begin(), load->expected.end());
    result.pending_speed_limit_mps = load->speed_limit_mps;
    return result;
}

bool MapPlanningContext::Robot::awaiting_load_state(const traffic::PlanningState& state) const {
    const auto& seen = *history.latest();
    if (load_changed_at != seen.sequence) return false;
    // У одного уже принятого State не может быть двух разных габаритов.
    const auto& id = seen.state.robot.motion.robot_id;
    const auto record = state.reservations.robots.find(id);
    if (record == state.reservations.robots.end() || !record->second.occupancy) return false;
    const auto& stop = record->second.occupancy->stationary;
    if (stop) return stop->sequence == seen.sequence;
    const auto moving = state.observations.find(id);
    return moving != state.observations.end() && moving->second.sequence == seen.sequence;
}

void MapPlanningContext::Robot::observe_wait(const traffic::PlanningEnvironment& environment,
                                             metrics::WaitMetrics& totals,
                                             const snapshots::ConfirmedMove& confirmed) {
    if (!verified || expired || (!confirmed.waiting_for_release && !wait.active())) return;
    const auto& seen = *history.latest();
    // Данные о ходе заказа и State могут поступить в разном порядке.
    if (!snapshots::confirms_boundary(environment, seen.state, confirmed)) return;
    wait.confirm(totals, confirmed.issued.base_end, confirmed.waiting_for_release);
}

const snapshots::Observation* MapPlanningContext::observation(const std::string& id) const {
    const auto it = robots_.find(id);
    if (it == robots_.end() || !it->second.verified) return nullptr;
    return &*it->second.history.latest();
}

MapResult<MapPlanningContext::Robot*> MapPlanningContext::verified_robot(const std::string& id) {
    const auto it = robots_.find(id);
    if (it == robots_.end()) return std::unexpected(PlanningFailure{MapFailure::UnknownRobot, id});
    if (recovering(id) || it->second.recovery_hold)
        return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, id});
    if (!it->second.verified) return std::unexpected(PlanningFailure{MapFailure::UnverifiedRobot, id});
    return &it->second;
}

MapResult<snapshots::Change> MapPlanningContext::observe(snapshots::LiveState state, snapshots::ClockSample now,
                                                         snapshots::Milliseconds timeout) {
    auto result = accept_state(std::move(state), now, timeout);
    observations_.received(result ? std::optional{*result} : std::nullopt, now.elapsed);
    return result;
}

MapResult<snapshots::Change> MapPlanningContext::accept_state(snapshots::LiveState state, snapshots::ClockSample now,
                                                              snapshots::Milliseconds timeout) {
    const auto id = state.robot.motion.robot_id;
    if (state.facts.map_id != environment_->id.map_id)
        return std::unexpected(PlanningFailure{MapFailure::WrongMap, id});
    if (id.empty() || state.stamp.session.dispatch_instance.empty())
        return std::unexpected(PlanningFailure{MapFailure::UnverifiedRobot, id});
    if (!dispatch_instance_.empty() && state.stamp.session.dispatch_instance != dispatch_instance_)
        return std::unexpected(PlanningFailure{snapshots::Issue::WrongSession, id});
    if (const auto slot = recoveries_.find(id); slot != recoveries_.end()) {
        auto& recovery = slot->second;
        if (recovery.remember(state.stamp) && recovery.staged) {
            const auto& stamp = recovery.staged->robot.history.latest()->state.stamp;
            if (state.stamp.session != stamp.session || state.stamp.header_id != stamp.header_id) {
                recovery.staged.reset();
                inputs_changed();
            }
        }
        return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, id});
    }
    auto it = robots_.find(id);
    if (it == robots_.end())
        it = robots_.emplace(id, Robot{snapshots::ObservationHistory{id, state.stamp.session}}).first;
    auto& robot = it->second;
    auto change = robot.history.accept(std::move(state), now, timeout);
    if (!change) {
        robot.wait.interrupt(observations_.waits());
        robot.verified = false;
        inputs_changed();
        return std::unexpected(PlanningFailure{change.error().issue, id});
    }
    if (*change == snapshots::Change::Duplicate || *change == snapshots::Change::OutOfOrder) return *change;
    const bool changed = !robot.verified || robot.awaiting_pick_state || *change == snapshots::Change::Updated;
    robot.awaiting_pick_state = false;
    if (changed) {
        ++robot.revision;
        if (robot.move && robot.verified) traffic_changed();
        else inputs_changed();
    }
    robot.verified = true;
    robot.expired = false;
    robot.wait.observe(observations_.waits(), *robot.history.latest(), now.elapsed, timeout);
    if (robot.pending && robot.pending->reply) {
        const auto applied = reconcile_command(robot, now.elapsed);
        if (!applied) return std::unexpected(applied.error());
    } else if (robot.settled && robot.settled->awaiting_progress) {
        if (reconcile_progress(robot, now.elapsed) == dispatch::Handling::Progress && !changed) {
            ++robot.revision;
            traffic_changed();
        }
    } else if (robot.move && !robot.pending) {
        robot.observe_wait(*environment_, observations_.waits(), *robot.move);
    }
    return *change;
}

MapResult<> MapPlanningContext::set_access(const std::string& id, snapshots::AssignmentAccess access,
                                           std::optional<std::string> station_id) {
    auto entry = verified_robot(id);
    if (!entry) return std::unexpected(entry.error());
    auto& robot = **entry;
    if (robot.access.availability == access.availability && robot.access.reason == access.reason &&
        robot.access.allowed == access.allowed && robot.station_id == station_id) return {};
    ++robot.revision;
    robot.access = std::move(access);
    robot.station_id = std::move(station_id);
    inputs_changed();
    return {};
}

void MapPlanningContext::set_queue(snapshots::MissionQueue queue, assignment::Confirm confirm,
                                   assignment::MayMove may_move) {
    may_move_ = std::move(may_move);
    queue_ = std::move(queue);
    confirm_assignments_ = std::move(confirm);
    inputs_changed();
}

MapResult<> MapPlanningContext::record_move(snapshots::ConfirmedMove move) {
    const auto& route = move.issued;
    const auto& id = route.id.robot_id;
    auto entry = verified_robot(id);
    if (!entry) return std::unexpected(entry.error());
    auto& robot = **entry;
    if (robot.pending) return std::unexpected(PlanningFailure{MapFailure::PendingCommand, id});
    if (robot.binding && !robot.binding->matches(move))
        return std::unexpected(PlanningFailure{MapFailure::WrongAssignment, id});
    const auto& extension = route.pending_extension;
    if (route.id.environment != environment_->id || route.base_end > route.edges.size() ||
        move.confirmed_visit > route.base_end || robot.retired ||
        (extension && (extension->command_id.empty() || extension->end_visit <= route.base_end ||
                       extension->end_visit > route.edges.size())) ||
        (robot.move && !snapshots::continues(*robot.move, move)))
        return std::unexpected(PlanningFailure{MapFailure::WrongExecution, id});
    robot.observe_wait(*environment_, observations_.waits(), move);
    if (robot.move && *robot.move == move) return {};
    if (!robot.move) {
        robot.move_sequence = robot.history.latest()->sequence;
        inputs_changed();
    } else {
        traffic_changed();
    }
    ++robot.revision;
    robot.move = std::move(move);
    return {};
}

MapResult<> MapPlanningContext::confirm_stop(const traffic::ExecutionId& execution) {
    const auto& id = execution.robot_id;
    auto entry = verified_robot(id);
    if (!entry) return std::unexpected(entry.error());
    auto& robot = **entry;
    if (robot.pending) return std::unexpected(PlanningFailure{MapFailure::PendingCommand, id});
    if (!robot.move || robot.move->issued.id != execution)
        return std::unexpected(PlanningFailure{MapFailure::WrongExecution, id});
    if (pending(robot.move->issued)) return std::unexpected(PlanningFailure{MapFailure::PendingCommand, id});
    const auto& seen = *robot.history.latest();
    const auto& facts = seen.state.facts;
    if (seen.sequence <= robot.move_sequence || facts.order_update != robot.move->order_update ||
        facts.node_sequence / 2 < robot.move->confirmed_visit ||
        !stopped_on_route(environment_->network(), robot.move->issued, facts))
        return std::unexpected(PlanningFailure{MapFailure::UnconfirmedStop, id});
    // Право остаётся в PlanningState, пока ядро не подтвердит стоянку по новому снимку.
    ++robot.revision;
    robot.wait.interrupt(observations_.waits());
    robot.retired = execution;
    // Закрытый шаг нельзя запустить снова по тому же назначению после снятия защиты.
    robot.binding_stopped = robot.binding.has_value();
    robot.move.reset();
    inputs_changed();
    return {};
}

MapResult<> MapPlanningContext::begin_load_change(const std::string& id, LoadChange change) {
    auto entry = verified_robot(id);
    if (!entry) return std::unexpected(entry.error());
    auto& robot = **entry;
    if (robot.pending) return std::unexpected(PlanningFailure{MapFailure::PendingCommand, id});
    if (robot.load) return std::unexpected(PlanningFailure{MapFailure::PendingLoad, id});
    const auto& seen = *robot.history.latest();
    const auto& motion = seen.state.robot.motion;
    const auto& current = motion.geometry->loads;
    auto limit = change.speed_limit_mps;
    if (change.operation_id.empty() || !current || (current->empty() && change.expected_loads.empty()) ||
        (limit && (!std::isfinite(*limit) || *limit <= 0.)))
        return std::unexpected(PlanningFailure{MapFailure::UnconfirmedLoad, id});
    const auto profile = environment_->profiles().find(motion.geometry->profile_id);
    if (profile == environment_->profiles().end())
        return std::unexpected(PlanningFailure{snapshots::Issue::WrongProfile, id});
    auto shape = *motion.geometry;
    shape.pending_loads = change.expected_loads;
    if (!traffic::make_footprint(profile->second, shape))
        return std::unexpected(PlanningFailure{MapFailure::UnconfirmedLoad, id});
    if (motion.load_speed_limit_mps && (!limit || *motion.load_speed_limit_mps < *limit))
        limit = motion.load_speed_limit_mps;
    ++robot.revision;
    robot.load = LoadHold{std::move(change.operation_id), seen.sequence, *current,
                          std::move(change.expected_loads), limit};
    robot.load_changed_at = seen.sequence;
    inputs_changed();
    return {};
}

MapResult<> MapPlanningContext::confirm_load_change(const std::string& id, std::string_view operation_id,
                                                    std::uint64_t observation_sequence) {
    auto entry = verified_robot(id);
    if (!entry) return std::unexpected(entry.error());
    auto& robot = **entry;
    const auto& seen = *robot.history.latest();
    if (!robot.load || robot.load->operation_id != operation_id || observation_sequence != seen.sequence ||
        seen.sequence <= robot.load->started_after || seen.state.facts.operating || seen.state.facts.interrupted ||
        seen.state.robot.motion.geometry->loads != robot.load->expected)
        return std::unexpected(PlanningFailure{MapFailure::UnconfirmedLoad, id});
    ++robot.revision;
    robot.load.reset();
    robot.load_changed_at = seen.sequence;
    inputs_changed();
    return {};
}

} // namespace fleet_control::planning
