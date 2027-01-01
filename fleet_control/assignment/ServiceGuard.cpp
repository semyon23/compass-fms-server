#include "assignment/ServiceSchedule.hpp"

#include "missions/MissionLifecycle.hpp"

#include <algorithm>
#include <cmath>

namespace fleet_control::planning::service {
namespace {
namespace core = mission_planning_core;
using Type = core::MissionType;

bool has_work(const MapPlanningContext& map, const MissionCatalog& catalog, const requirements::Stations& rules,
              const core::RobotSnapshot& robot, snapshots::WallTime now) {
    const auto& env = map.environment();
    auto work = assignment::project(env, rules, catalog).queue;
    if (work.missions.empty()) return false;
    std::erase_if(work.constraints, [&](const auto& rule) { return rule.robot_id != robot.robot_id; });
    core::AssignmentSnapshot snapshot{{env.id.map_id, env.id.map_version, 1}, now, {robot},
                                      std::move(work.missions), std::move(work.constraints)};
    const auto pairs = core::MissionPlanner{}.prepare_candidates(snapshot);
    return !pairs || !pairs->candidates.empty();
}

bool fresh(const snapshots::Observation& seen, snapshots::ClockSample now, snapshots::Milliseconds timeout) {
    return now.elapsed >= seen.observed_at && now.elapsed - seen.observed_at <= timeout;
}

bool target_reached(const snapshots::LiveState& state) {
    const auto& facts = state.facts;
    const auto& level = facts.charge_percent;
    const auto& maximum = facts.charging_limits.maximum_percent;
    return facts.charging && !facts.driving && !facts.interrupted && level && maximum &&
           std::isfinite(*level) && *level <= 100. && *level >= *maximum && *maximum > 0. &&
           state.robot.assignment && supports(*state.robot.assignment, "stopCharging", core::ActionScope::Instant);
}

} // namespace

assignment::ServiceGate ServiceSchedule::gate(const MapPlanningContext& map, const MissionCatalog& catalog,
                                               requirements::Stations rules, runtime::Clock clock) const {
    return [this, &map, &catalog, rules = std::move(rules), clock = std::move(clock)](const Mission& job) {
        return clock && allowed(map, job, catalog, rules, clock());
    };
}

bool ServiceSchedule::allowed(const MapPlanningContext& map, const Mission& job, const MissionCatalog& catalog,
                               const requirements::Stations& rules, snapshots::ClockSample now) const {
    const auto& id = job.requested_robot_id;
    const auto it = reservations_.find(id);
    if (!same_registration(job) || !job.service || it == reservations_.end() || job.id != it->second.job.id ||
        job.map_id != map.environment().id.map_id || job.service->map_version != map.environment().id.map_version ||
        !same_request(it->second.job, job) || (job.state != "QUEUED" && job.state != "ASSIGNED")) return false;
    const auto& held = it->second;
    if (!map.service_start_allowed(id, job.id, now, held.timeout) || !available(held.space, id, map.state())) return false;
    const auto& state = map.observation(id)->state;
    const auto& facts = state.facts;
    if (state.stamp.session != held.session || facts.node_id != held.origin ||
        map.environment().id != held.environment || state.robot.motion.geometry != held.geometry) return false;

    const auto robot = map.service_candidate(id);
    if (robot.availability != core::Availability::Ready || has_work(map, catalog, rules, robot, now.wall)) return false;
    const auto accepts = [&](Type type) { return std::ranges::contains(robot.allowed_mission_types, type); };
    const auto& limits = facts.charging_limits;
    const auto& level = facts.charge_percent;
    if (job.service->kind == ServiceKind::Charging)
        return policy_.auto_charging && accepts(Type::Charging) && charge_due(level, limits) &&
               supports(robot, "startCharging", core::ActionScope::Node) &&
               supports(robot, "stopCharging", core::ActionScope::Instant);
    if (policy_.auto_charging && (!level || !limits.minimum_percent || *level <= *limits.minimum_percent)) return false;
    if (job.service->kind == ServiceKind::ClearPath)
        return policy_.clear_path && accepts(Type::ClearPath) && map.needs_clearance(id, job.service->waiting_for);
    return policy_.auto_parking && accepts(Type::Parking) && now.elapsed - held.idle_since >= policy_.idle_timeout &&
           !(level && limits.minimum_percent && *level <= *limits.minimum_percent);
}

bool ServiceSchedule::withdraw(MapPlanningContext& map, Mission& job, snapshots::ClockSample now) {
    const auto& id = job.requested_robot_id;
    const auto it = reservations_.find(id);
    if (it == reservations_.end() || it->second.job.id != job.id || !job.service || job.started_at_ms ||
        job.current_step || (job.state != "QUEUED" && job.state != "ASSIGNED") ||
        !map.service_start_allowed(id, job.id, now, it->second.timeout)) return false;
    if (job.state == "ASSIGNED") {
        const auto* binding = map.binding(id);
        if (!binding || binding->mission.mission_id != job.id || !map.release_assignment(id, binding->source)) return false;
    }
    mission_lifecycle::finish_unstarted(job, std::nullopt, now.wall.time_since_epoch().count());
    reservations_.erase(it);
    evaluation_.reset();
    ++revision_;
    return true;
}

std::vector<StopCharging> ServiceSchedule::reconcile(const MapPlanningContext& map, const MissionCatalog& catalog,
                                                      snapshots::ClockSample now) {
    std::vector<StopCharging> stops;
    if (map.needs_review() || map.running() || !map.inputs_available() || map.has_replacement() ||
        !map.state().unreconciled.empty() || !map.state().connection_losses.empty()) return stops;
    const auto& robots = map.state().reservations.robots;
    const auto confirmed = [&](const std::string& id, std::uint64_t sequence, snapshots::Milliseconds timeout)
        -> const traffic_planning_core::RobotReservations* {
        const auto* seen = map.observation(id);
        const auto record = robots.find(id);
        if (!seen || !fresh(*seen, now, timeout) || seen->sequence <= sequence ||
            record == robots.end() || record->second.unbounded) return nullptr;
        const auto& occupied = record->second.occupancy;
        if (!occupied || !occupied->confirmed || occupied->observed_at != seen->observed_at ||
            (occupied->stationary && occupied->stationary->sequence != seen->sequence)) return nullptr;
        return &record->second;
    };
    const auto still_held = [](const auto& record, const Space& space) {
        return overlaps_stop(space, record.occupancy->space) ||
               std::ranges::any_of(record.committed, [&](const auto& right) { return overlaps_stop(space, right.space); });
    };
    const auto freed = std::erase_if(occupied_, [&](const auto& item) {
        const auto& [id, place] = item;
        if (place.map_version != map.environment().id.map_version || !same_registration(place.job)) return false;
        const auto* record = confirmed(id, place.observation, place.timeout);
        return record && !still_held(*record, place.place);
    });
    if (freed) {
        evaluation_.reset();
        ++revision_;
    }

    const auto released = [&](const std::string& id, Reservation& held) {
        if (!same_registration(held.job)) return false;
        const auto* current = catalog.latest(held.job.id);
        if (!current) current = catalog.last_service(id, held.job.id);
        if (current) {
            if (!same_registration(*current)) return false;
            held.seen_in_catalog = true;
            if (!held.job.finished() && current->finished()) held.job = *current;
            if (held.job.service->kind == ServiceKind::Charging && current->robot_id == id &&
                (current->state == "RUNNING" || current->state == "COMPLETED"))
                held.charging_job_started = true;
        }
        if (!held.seen_in_catalog || held.job.map_id != map.environment().id.map_id ||
            held.job.service->map_version != map.environment().id.map_version) return false;
        const auto* record = confirmed(id, held.observation, held.timeout);
        if (!record) return false;
        const auto* seen = map.observation(id);
        const auto& state = seen->state;
        if (held.job.service->kind == ServiceKind::Charging && state.facts.node_id == held.job.service->approach &&
            held.charging_job_started && state.stamp.session == held.session &&
            (state.facts.mission_id.empty() || state.facts.mission_id == held.job.id) &&
            overlaps_stop(held.space, record->occupancy->space)) {
            if (state.facts.charging) held.charging_observed = true;
            if (held.stop == StopOutcome::NotRequested && target_reached(state)) {
                stops.push_back({id, held.job.id, state.stamp.session, seen->sequence});
                held.stop = StopOutcome::Requested;
            }
            // Финальный статус startCharging может обогнать первый State с charging=true.
            if (!held.charging_observed) return false;
        }
        if ((current && !current->finished()) || state.facts.charging || map.binding(id)) return false;
        // Можно принять следующую работу или зарядку, сохраняя всё место до подтверждённого выезда.
        if (still_held(*record, held.space)) {
            if (occupied_.contains(id) || !record->occupancy->stationary ||
                state.facts.node_id != held.job.service->approach) return false;
            occupied_.emplace(id, Occupied{held.space, held.timeout, seen->sequence, held.job.service->map_version,
                                           held.job, held.charging_observed, held.stop});
        }
        evaluation_.reset();
        ++revision_;
        return true;
    };
    for (auto it = reservations_.begin(); it != reservations_.end();) {
        if (released(it->first, it->second)) it = reservations_.erase(it);
        else ++it;
    }
    return stops;
}

} // namespace fleet_control::planning::service
