#include "assignment/ServiceSchedule.hpp"
#include "missions/MissionTrace.hpp"
#include "missions/Visits.hpp"

#include "missions/MissionLifecycle.hpp"

#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::service {
namespace {
namespace core = mission_planning_core;
namespace traffic = traffic_planning_core;

std::vector<Site> sites(const traffic::TransportNetwork& graph, const requirements::Stations& rules) {
    std::vector<Site> result;
    for (const auto& [id, station] : graph.stations) {
        using enum traffic::StationKind;
        if (station.kind != Parking && station.kind != Charging && station.kind != Waiting) continue;
        const std::vector<std::vector<std::string>> arrivals{graph.destinations(id)};
        if (arrivals.front().empty()) continue;
        Mission target;
        target.steps.push_back({id});
        try {
            auto stop = requirements::read_steps(target, arrivals, rules);
            result.push_back({id, station.kind, std::move(stop.steps.front().arrivals)});
        } catch (const std::invalid_argument&) {
            // Отсутствие допуска на одной станции не закрывает остальные.
        }
    }
    return result;
}

Mission document(const Proposal& proposal, const traffic::EnvironmentId& map, snapshots::WallTime now) {
    const auto& pair = proposal.assignment.candidate;
    Mission job;
    job.id = boost::uuids::to_string(boost::uuids::random_generator{}());
    job.map_id = map.map_id;
    job.priority = 0;
    job.requested_robot_id = pair.robot_id;
    job.created_at_ms = job.updated_at_ms = now.time_since_epoch().count();
    job.trace.source = "SYSTEM";
    job.trace.map_version = map.map_version;
    mission_trace::enqueue(job, job.created_at_ms);
    job.steps.push_back({pair.target_id});
    job.step_states.resize(1);
    ServiceKind kind;
    switch (proposal.need.type) {
    case core::MissionType::ClearPath:
        kind = ServiceKind::ClearPath;
        job.name = "CLEAR_PATH";
        break;
    case core::MissionType::Parking:
        kind = ServiceKind::Parking;
        job.name = "PARKING";
        break;
    case core::MissionType::Charging:
        kind = ServiceKind::Charging;
        job.name = "CHARGING";
        job.steps.front().actions.push_back({{"actionType", "startCharging"}, {"blockingType", "HARD"}});
        break;
    default: throw std::logic_error("unexpected service mission type");
    }
    job.service = ServiceOrder{kind, pair.arrival_node_id, proposal.need.waiting_for, map.map_version};
    visits::prepare(job);
    return job;
}

} // namespace

void ServiceSchedule::configure(const compass_config::Automation& settings, std::uint64_t revision) {
    if (revision < policy_.revision) return;
    const Policy next{revision, settings.clear_path, settings.auto_parking, settings.auto_charging,
                      settings.parking_idle_timeout};
    if (next == policy_) return;
    policy_ = next;
    evaluation_.reset();
    ++revision_;
}

MapResult<bool> ServiceSchedule::restore(MapPlanningContext& map, snapshots::SnapshotContext context,
                                         const MissionCatalog& catalog) {
    const auto& env = map.environment().id;
    std::optional<Frame> frame;
    std::map<std::string, Reservation> restored;
    for (const auto* job : catalog.services_on(env.map_id)) {
        const auto& id = job->requested_robot_id;
        const auto invalid = std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, id});
        if (!same_registration(*job)) return invalid;
        const auto* seen = map.observation(id);
        const auto existing = reservations_.find(id);
        if (existing != reservations_.end()) {
            if (existing->second.job.id != job->id) return invalid;
            if (seen && existing->second.session == seen->state.stamp.session && existing->second.environment == env)
                continue;
        }
        if (!seen || !seen->state.robot.motion.geometry || job->steps.size() != 1 || restored.contains(id) ||
            job->service->map_version != env.map_version || context.clock.elapsed < seen->observed_at ||
            context.clock.elapsed - seen->observed_at > context.state_timeout) return invalid;
        const auto* binding = map.binding(id);
        if (job->state == "QUEUED") {
            if (!map.service_start_allowed(id, {}, context.clock, context.state_timeout)) return invalid;
        } else if (job->robot_id != id || !binding || binding->mission.mission_id != job->id) {
            return invalid;
        }
        if (!frame) {
            auto current = map.service_frame(context, {});
            if (!current) return std::unexpected(current.error());
            frame.emplace(std::move(*current));
        }
        auto space = reserved_space(*frame, id, job->steps.front().node_id, job->service->approach);
        if (!space) return invalid;
        const auto& state = seen->state;
        restored.emplace(id, Reservation{*job, std::move(*space), state.stamp.session, env,
            *state.robot.motion.geometry, state.facts.node_id, context.state_timeout, context.clock.elapsed,
            seen->sequence, StopOutcome::NotRequested, true, job->state == "RUNNING",
            job->state == "RUNNING" && state.facts.node_id == job->service->approach && state.facts.charging});
    }
    if (restored.empty()) return false;
    for (auto& [id, held] : restored) {
        if (const auto previous = reservations_.find(id); previous != reservations_.end()) {
            const auto outcome = previous->second.stop;
            held.stop = outcome == StopOutcome::Requested ? StopOutcome::Unknown : outcome;
            held.charging_observed |= previous->second.charging_observed;
        }
        reservations_.insert_or_assign(id, std::move(held));
    }
    evaluation_.reset();
    ++revision_;
    return true;
}

MapResult<Search> ServiceSchedule::prepare(MapPlanningContext& map, snapshots::SnapshotContext context,
                                           const requirements::Stations& rules, const MissionCatalog& catalog) {
    const auto& env = map.environment();
    for (const auto* job : catalog.services_on(env.id.map_id)) {
        const auto it = reservations_.find(job->requested_robot_id);
        if (it == reservations_.end() || it->second.job.id != job->id)
            return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, job->requested_robot_id});
        it->second.seen_in_catalog = true;
    }
    auto work = assignment::project(env, rules, catalog);
    auto frame = map.service_frame(std::move(context), std::move(work.queue));
    if (!frame) return std::unexpected(frame.error());
    Input input{std::move(*frame), policy_, ++revision_, catalog.revision(env.id.map_id),
                sites(env.network(), rules), {}, {}, {}, {}};
    for (const auto& [id, held] : reservations_) {
        if (held.job.map_id != env.id.map_id || held.job.service->map_version != env.id.map_version)
            return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, id});
        input.claims.emplace(id, held.space);
    }
    for (const auto& [id, occupied] : occupied_) {
        if (occupied.map_version != env.id.map_version)
            return std::unexpected(PlanningFailure{MapFailure::RecoveryRequired, id});
        input.frame.occupied.push_back(occupied.place.stop);
    }
    idle_.update(input);
    return Search{std::move(input)};
}

MapResult<std::vector<Mission>> ServiceSchedule::reserve(const MapPlanningContext& map, const MissionCatalog& catalog,
                                                         const Search& search, const Result& result,
                                                         snapshots::ClockSample now) {
    const auto& input = search.input();
    const auto& frame = input.frame;
    const auto& env = map.environment().id;
    const auto stale = std::unexpected(PlanningFailure{MapFailure::OutdatedResult});
    if (result.source != frame.source || input.revision != revision_ || input.policy != policy_ ||
        now.wall < frame.settings.clock.wall ||
        catalog.revision(env.map_id) != input.catalog_revision || !map.service_current(frame, now.elapsed)) return stale;

    std::vector<Mission> jobs;
    std::map<std::string, Reservation> batch;
    for (const auto& proposal : result.proposals) {
        const auto& id = proposal.assignment.candidate.robot_id;
        const auto* seen = map.observation(id);
        if (!seen || !seen->state.robot.motion.geometry || !input.needs.contains(id) || reservations_.contains(id) || batch.contains(id) ||
            !map.service_start_allowed(id, {}, now, frame.settings.state_timeout)) return stale;
        auto job = document(proposal, env, now.wall);
        if (registration_) {
            job.trace.registration = registration_(id);
            if (job.trace.registration.empty()) return stale;
        }
        if (!mission_lifecycle::valid_active(job)) return std::unexpected(PlanningFailure{MapFailure::WrongAssignment, id});
        batch.emplace(id, Reservation{job, proposal.space, seen->state.stamp.session, env,
                                      *seen->state.robot.motion.geometry, seen->state.facts.node_id,
                                      frame.settings.state_timeout, proposal.need.idle_since, seen->sequence});
        jobs.push_back(std::move(job));
    }
    remember_evaluation(input, result);
    // До первой асинхронной записи закрепляем все выбранные места одновременно.
    if (!batch.empty()) {
        reservations_.merge(batch);
        ++revision_;
    }
    return jobs;
}

void ServiceSchedule::creation_failed(const Mission& job) {
    const auto it = reservations_.find(job.requested_robot_id);
    if (it == reservations_.end() || it->second.job.id != job.id || it->second.seen_in_catalog) return;
    reservations_.erase(it);
    evaluation_.reset();
    ++revision_;
}

} // namespace fleet_control::planning::service
