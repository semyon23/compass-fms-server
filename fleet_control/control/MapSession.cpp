#include "control/MapSession.hpp"

#include "alarms/AlarmEngine.hpp"
#include "assignment/AssignmentReports.hpp"
#include "missions/MissionTrace.hpp"
#include "fleet/AvailabilityTracker.hpp"
#include "fleet/PlanningFleet.hpp"
#include "fleet/RobotMapPolicy.hpp"
#include "fleet/PlanningObservations.hpp"
#include "maps/MapStore.hpp"

#include <spdlog/spdlog.h>

#include <chrono>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning {
namespace {
using namespace std::chrono_literals;
constexpr auto approach_window = 60s;
// Для наблюдения уже выданного пути. Стартовый радиус берётся отдельно из настроек FMS.
constexpr double execution_tolerance_m = 0.1;
}

MapSession::MapSession(ControlInputs inputs, std::string id)
    : inputs_(inputs), id_(std::move(id)), schedule_(std::make_shared<service::ServiceSchedule>(
          [&availability = inputs.availability](const auto& robot) { return availability.registration(robot); })),
      commands_(dispatch::map_channel(inputs.runtime, id_, inputs.clock,
          [this](const auto& target) { return admission(target); },
          [this](const auto& event) { delivery(event); },
          dispatch::planning_transport(inputs.services, inputs.io, inputs.runtime.executor(),
              [this](const auto& command) { return start_input(command); }))),
      reader_(dispatch::recovery_transport(inputs.services, inputs.io)),
      recovery_(dispatch::recovery_owner(inputs.runtime, id_, inputs.maps, inputs.missions, inputs.clock,
          {inputs.config.service.monitoring.state_timeout, approach_window, execution_tolerance_m},
          [id = id_](const std::string& robot, dispatch::RecoveryFault fault) {
              spdlog::warn("[recovery] map={} robot={} fault={}", id, robot, static_cast<int>(fault));
          }), reader_, commands_) {
    schedule_->configure(inputs.config.service.automation, inputs.config.revision);
}

MapPlanningContext& MapSession::context() const {
    return *inputs_.maps.context(id_);
}

void MapSession::reconfigure() {
    const auto& config = inputs_.config;
    search_ = runtime::search_options(config.service.traffic);
    policy_ = runtime::assignment_policy(config.service.missions, approach_window);
    schedule_->configure(config.service.automation, config.revision);
}

void MapSession::attach() {
    context().require_inventory(true);
    const auto& config = inputs_.config.service;
    auto cycle = runtime::movement_cycle(config, {}, execution_tolerance_m, [this](MapResult<> result) {
        if (result) reviewed();
        else if (!inputs_.trace_missions.empty()) spdlog::debug("[movement] deferred map={}", id_);
    });
    cycle.missions = assignment::selection(config.missions, approach_window,
        [this](MapResult<assignment::Applied> result) {
            if (!result) return;
            auto reports = assignment::reports(*result, [this](const std::string& robot) {
                return inputs_.availability.registration(robot);
            });
            const auto now = now_ms();
            for (auto& [id, report] : reports) {
                auto* job = inputs_.missions.find(id);
                if (!job || job->map_id != id_) continue;
                if (report.robot.empty() && !job->requested_robot_id.empty()) {
                    if (const auto* robot = inputs_.availability.operator_spec(job->requested_robot_id)) {
                        auto conflict = robot_map::conflict(*robot, id_);
                        if (!conflict.empty()) report.reason = std::move(conflict);
                    }
                }
                if (assignment::apply_report(*job, std::move(report), result->evaluated_at_ms, now)) {
                    job->trace.map_instance = inputs_.documents.instance(id_);
                    job->trace.map_version = result->source.environment.map_version;
                    inputs_.missions.record_trace(*job);
                }
            }
            for (const auto& binding : result->bindings) {
                const auto& pair = binding.assignment.candidate;
                if (inputs_.tracing(pair.mission_id))
                    spdlog::info("[assignment] map={} robot={} mission={}", id_, pair.robot_id, pair.mission_id);
            }
        });
    cycle.commands = commands_.commands();
    cycle.published = [this](const auto& status) { inputs_.alarms.on_movement(status); };
    settings_ = cycle.settings;
    search_ = cycle.search;
    policy_ = cycle.missions->policy;
    if (!inputs_.runtime.attach(id_, std::move(cycle))) throw std::logic_error("Cannot attach map " + id_);
}

void MapSession::notify() {
    const auto revision = context().input_revision();
    if (instance_.empty() || notified_ == revision) return;
    notified_ = revision;
    inputs_.runtime.notify(id_);
}

void MapSession::disconnect() {
    if (instance_.empty()) return;
    ++generation_;
    instance_.clear();
    steps_.clear();
    reading_.clear();
    auto& map = context();
    recovery_.disconnect(map);
    for (const auto& robot : inputs_.fleet.roster(id_)) commands_.suspend(robot);
}

bool MapSession::connect(const std::string& instance) {
    auto& map = context();
    const auto& fleet = inputs_.availability;
    if (instance.empty() || instance != fleet.traffic_instance() || !inputs_.missions.loaded() ||
        !fleet.assessment_fleet_ready() || !inputs_.documents.loaded()) {
        disconnect();
        return false;
    }
    if (instance == instance_) return true;
    if (map.running()) return false;
    disconnect();
    const auto first = map.dispatch_instance().empty();
    if (first && !map.inputs_available()) return false;
    const auto roster = inputs_.fleet.roster(id_);
    if (!recovery_.restart(map, instance, roster, first ? recovery::Cause::Restart : recovery::Cause::StreamLost))
        return false;
    instance_ = instance;
    settings_.dispatch_instance = instance;
    // Повторно предъявляем только живые State этой подписки. Их исходное время не изменяется.
    inputs_.fleet.map_loaded(id_);
    synchronize();
    return true;
}

void MapSession::refresh(const std::string& instance) {
    if (!connect(instance)) return;
    auto& map = context();
    recovery_.refresh(map);
    for (const auto& robot : inputs_.fleet.roster(id_)) {
        if (recovery_.pending(robot)) continue;
        commands_.review(robot);
        if (steps_.contains(robot) || map.needs_progress_read(robot)) read_step(robot);
        inputs_.fleet.restore_access(map, robot);
    }
    for (auto* job : inputs_.missions.active())
        if (job->map_id == id_ && job->state == "CANCELING") apply_cancel(*job);
    notify();
    automation();
}

void MapSession::synchronize() {
    auto& map = context();
    if (!inputs_.missions.loaded()) return;
    const auto* rules = inputs_.maps.stations(map.assignment_environment().id);
    if (!rules) return;
    auto deferred = service::synchronize(*schedule_, map, *rules, inputs_.missions, inputs_.clock);
    for (const auto& [id, reason] : deferred) {
        if (inputs_.tracing(id)) spdlog::info("[assignment] {} deferred: {}", id, reason);
        auto* job = inputs_.missions.find(id);
        if (!job || job->state != "QUEUED") continue;
        const auto old = job->trace.wait;
        mission_trace::wait(*job, reason.starts_with("waiting for drop source") ? "DROP_SOURCE_PENDING"
                                                                             : "INVALID_REQUIREMENTS", now_ms());
        if (old != job->trace.wait) {
            job->trace.assignment = nullptr;
            job->trace.candidates.reset();
            inputs_.missions.record_trace(*job);
        }
    }
    notify();
}

void MapSession::sample(MapPlanningContext& map, const snapshots::LiveState& sample) {
    if (instance_.empty() || sample.stamp.session.dispatch_instance != instance_) return;
    const auto& id = sample.robot.motion.robot_id;
    if (map.recovering(id)) recovery_.observed(map, sample);
    else {
        commands_.state_received(map, id);
        if (map.needs_progress_read(id)) read_step(id);
    }
    notify();
}

void MapSession::recheck(const std::string& robot, recovery::Cause cause) {
    auto& map = context();
    if (instance_.empty() || map.recovering(robot)) return;
    if (!recovery_.interrupt(map, robot, cause)) {
        disconnect();
        return;
    }
    steps_.erase(robot);
    if (cause == recovery::Cause::Recheck) {
        const auto* profile = inputs_.fleet.profile(robot);
        const auto* status = inputs_.availability.live_status(robot, instance_);
        if (profile && status) {
            auto state = snapshots::read_live_state(instance_, *profile, *status);
            if (state) recovery_.observed(map, *state);
        }
    }
    notify();
}

void MapSession::departed(const std::string& robot) {
    recovery_.departed(robot);
    ++generation_;
    notify();
}

void MapSession::lost(const std::string& robot) {
    if (context().tracks_robot(robot)) recheck(robot, recovery::Cause::LinkLost);
}

void MapSession::record_wait(const MapPlanningContext& map, const std::string& robot) {
    const auto* binding = map.binding(robot);
    if (!binding || map.recovering(robot)) return;
    auto* job = inputs_.missions.find(binding->mission.mission_id);
    if (!job || job->map_id != id_ || job->robot_id != robot || job->trace.registration.empty() ||
        job->trace.registration != inputs_.availability.registration(robot) ||
        (job->state != "ASSIGNED" && job->state != "RUNNING")) return;
    auto& current = job->trace.wait;
    const auto* wait = map.traffic_wait(robot);
    if (!wait) {
        if (!current || current->id.empty()) return;
        current.reset();
        mission_trace::refresh_wait(*job, now_ms());
    } else {
        const auto id = movement::wait_id(job->trace.registration, job->id, binding->visit_index(), *wait);
        const auto reason = movement::wait_code(*wait);
        const bool same = current && current->id == id;
        if (same && current->reason == reason) return;
        const auto clock = inputs_.clock();
        const auto wall = [&](auto time) { return (clock.wall + (time - clock.elapsed)).time_since_epoch().count(); };
        current = MissionWait{reason, same ? current->since : wall(wait->since), wall(wait->reason_since), id};
    }
    inputs_.missions.record_trace(*job);
}

void MapSession::reviewed() {
    if (inputs_.config.logging.planning_diagnostics && !context().timeline().cycles().empty()) {
        const auto& cycle = context().timeline().cycles().back();
        spdlog::info("[planning] map={} cycle={} groups={} participants={}",
                     id_, cycle.id.sequence, cycle.groups.size(), cycle.robots.size());
    }
    if (instance_.empty()) return;
    auto& map = context();
    recovery_.reviewed(map);
    for (const auto& id : inputs_.fleet.roster(id_)) {
        inputs_.fleet.restore_access(map, id);
        record_wait(map, id);
    }
    notify();
}

bool MapSession::editable() const {
    const auto& map = context();
    if (!inputs_.missions.loaded() || instance_.empty() || !map.inventory_ready() || map.running() ||
        !map.inputs_available() || !map.state().unreconciled.empty() || !map.state().connection_losses.empty() ||
        map.has_replacement() || searching_) return false;
    for (const auto* job : inputs_.missions.active())
        if (job->map_id == id_ && (job->state != "QUEUED" || job->service)) return false;
    for (const auto& [robot, record] : map.state().reservations.robots)
        if (record.unbounded || record.route || !record.committed.empty() || map.binding(robot) ||
            recovery_.pending(robot) || !record.occupancy || !record.occupancy->stationary) return false;
    return true;
}

} // namespace fleet_control::planning
