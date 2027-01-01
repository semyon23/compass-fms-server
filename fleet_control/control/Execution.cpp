#include "control/MapSession.hpp"

#include "fleet/AvailabilityTracker.hpp"
#include "fleet/ExecutionRecovery.hpp"
#include "fleet/PlanningFleet.hpp"
#include "maps/MapStore.hpp"
#include "missions/DispatchStatus.hpp"
#include "missions/MissionLifecycle.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <utility>

namespace fleet_control::planning {

std::optional<dispatch::Admission> MapSession::admission(const dispatch::Destination& target) const {
    const auto& map = context();
    const auto& fleet = inputs_.availability;
    const auto* job = inputs_.missions.find(target.mission);
    const auto* binding = map.binding(target.robot);
    if (instance_.empty() || target.map != id_ || target.version != map.environment().id.map_version ||
        !map.inventory_ready() || !map.inputs_available() || map.has_replacement() || map.recovering(target.robot) ||
        inputs_.documents.editing(id_) || inputs_.documents.uncertain(id_) ||
        !job || job->robot_id != target.robot || job->map_id != id_ || !binding ||
        binding->mission.mission_id != job->id || !fleet.live_status(target.robot, instance_) ||
        !fleet.assessment_fleet_ready()) return {};
    const bool cancelling = job->state == "CANCELING";
    if (!cancelling && (steps_.contains(target.robot) || (job->state != "ASSIGNED" && job->state != "RUNNING")))
        return {};
    return dispatch::Admission{instance_, map.add_attempt(target.robot), generation_, cancelling};
}

std::optional<dispatch::StartInput> MapSession::start_input(const dispatch::Command& command) const {
    const auto& id = command.next.id.robot_id;
    const auto* job = inputs_.missions.find(command.binding.mission.mission_id);
    const auto* profile = inputs_.fleet.profile(id);
    const auto* status = inputs_.availability.live_status(id, instance_);
    if (!profile || !status || !job || job->map_id != id_ || job->robot_id != id || job->state != "ASSIGNED")
        return {};
    auto observation = robot::observation_from_status(*status);
    if (!observation) return {};
    return dispatch::StartInput{*job, *profile, std::move(*observation), search_};
}

void MapSession::delivery(const dispatch::DeliveryEvent& event) {
    const auto& target = event.target;
    if (const auto* fault = std::get_if<dispatch::Attention>(&event.result)) {
        spdlog::warn("[command] robot={} mission={} attention={}", target.robot, target.mission, static_cast<int>(*fault));
        if (*fault == dispatch::Attention::ReconciliationRequired || *fault == dispatch::Attention::JournalConflict)
            recheck(target.robot, recovery::Cause::Recheck);
        return;
    }
    const auto result = std::get<dispatch::Handling>(event.result);
    if (inputs_.tracing(target.mission))
        spdlog::info("[command] robot={} mission={} result={}", target.robot, target.mission, static_cast<int>(result));
    if (result == dispatch::Handling::Rejected) recheck(target.robot, recovery::Cause::Recheck);
    if (result == dispatch::Handling::CancelledBeforeSend) {
        auto* job = inputs_.missions.find(target.mission);
        if (job && job->state == "CANCELING") apply_cancel(*job);
    }
}

void MapSession::cancel(Mission& mission) {
    const auto now = inputs_.clock().wall.time_since_epoch().count();
    if (mission_lifecycle::request_cancel(mission, now) == mission_lifecycle::Cancel::NotifyDispatch)
        inputs_.missions.changed(mission, "cancel requested");
    apply_cancel(mission);
}

void MapSession::apply_cancel(Mission& job) {
    auto& map = context();
    const auto& id = job.robot_id;
    const auto* binding = map.binding(id);
    if (instance_.empty() || recovery_.pending(id) || !binding || binding->mission.mission_id != job.id ||
        !map.inventory_ready() || !inputs_.availability.live_status(id, instance_)) return;
    if (!job.started_at_ms && !job.current_step && map.release_assignment(id, binding->source)) {
        mission_lifecycle::finish_unstarted(job, {}, inputs_.clock().wall.time_since_epoch().count());
        inputs_.missions.changed(job, "cancelled before dispatch");
        return;
    }
    const auto version = map.environment().id.map_version;
    if (std::in_range<std::uint32_t>(version))
        commands_.cancel({id_, static_cast<std::uint32_t>(version), id, job.id}, map.add_attempt(id));
}

void MapSession::status(const fms::v1::MissionStatus& status) {
    const auto& robot = status.robot_id();
    auto* job = inputs_.missions.find(status.mission_id());
    if (!job || job->map_id != id_ || job->robot_id != robot || instance_.empty()) return;
    const auto* binding = context().binding(robot);
    if (recovery_.pending(robot) || !binding || binding->mission.mission_id != job->id) return;
    auto projected = dispatch_status::project(*job, status);
    if (!projected) return;
    if (projected->finished()) {
        // Финал публикуется только со сверенной версией контрольной точки.
        recheck(robot, recovery::Cause::Recheck);
        return;
    }
    if (projected->current_step && (std::cmp_not_equal(*projected->current_step, binding->step.index) ||
        projected->step_states.at(*projected->current_step).attempts != binding->step.attempt)) {
        // Каталог уже видит новый шаг. До сверки журнала оба шага закрыты для продления.
        steps_.insert(robot);
        *job = std::move(*projected);
        inputs_.missions.changed(*job, "dispatch step awaiting verification");
        read_step(robot);
        return;
    }
    commands_.status(instance_, status);
    *job = std::move(*projected);
    inputs_.missions.changed(*job, "dispatch status");
}

void MapSession::read_step(const std::string& robot) {
    if (reading_.contains(robot) || recovery_.pending(robot)) return;
    reading_.insert(robot);
    reader_.read({id_, instance_, {robot}, false},
        [weak = weak_from_this(), robot, generation = generation_](dispatch::SnapshotResult result) {
            const auto self = weak.lock();
            if (!self || generation != self->generation_) return;
            self->reading_.erase(robot);
            if (!result || !self->steps_.contains(robot) || self->recovery_.pending(robot)) return;
            const auto entry = result->robots.find(robot);
            if (entry == result->robots.end() || entry->second.failure || !entry->second.live) return;
            const auto& read = entry->second;
            auto& map = self->context();
            auto* job = self->inputs_.missions.find(read.live->status().mission_id());
            if (!job || job->map_id != self->id_ || job->robot_id != robot) return;
            auto next = dispatch_status::project(*job, read.live->status());
            if (!next || next->finished() || !dispatch::synchronize_step(map, *read.live, read.commands,
                self->inputs_.clock().elapsed, self->settings_.state_timeout)) return;
            self->steps_.erase(robot);
            *job = std::move(*next);
            self->inputs_.missions.changed(*job, "dispatch step verified");
            self->notify();
        });
}

RouteApi::Assessment MapSession::assess(const Mission& job, const std::string& robot) const {
    const auto& map = context();
    const auto* inventory = recovery_.inventory();
    if (instance_.empty() || !inventory || inventory->instance_id() != instance_ || !map.inventory_ready())
        return {false, "inventory unavailable", {}, 0};
    const auto deny = [&](const char* reason) -> RouteApi::Assessment {
        return {false, reason, instance_, inventory->revision()};
    };
    if (job.robot_id != robot || job.state != "RUNNING" || map.running() || map.needs_review() ||
        map.recovering(robot) || !map.inputs_available() || map.has_replacement() ||
        !inputs_.availability.live_status(robot, instance_) || inputs_.documents.editing(id_) ||
        inputs_.documents.uncertain(id_) || !inputs_.availability.assessment_fleet_ready() || steps_.contains(robot))
        return deny("no verified execution");
    if (!dispatch::confirms_active(*inventory, robot, job.id, map.add_attempt(robot)))
        return deny("execution not confirmed by Dispatch");
    const auto status = map.movement_status();
    if (!status.source || !map.current(*status.source)) return deny("route out of date");
    for (const auto& route : status.routes)
        if (route.robot_id == robot && route.mission_id == job.id && route.nodes.size() > 1)
            return {true, {}, instance_, inventory->revision()};
    return deny("no released route");
}

} // namespace fleet_control::planning
