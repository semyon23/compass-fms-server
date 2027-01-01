#include "assignment/PlanningAssignments.hpp"

#include "maps/MissionStops.hpp"
#include "missions/MissionLoads.hpp"

#include <set>
#include <stdexcept>
#include <utility>

namespace fleet_control::planning::assignment {
namespace {

namespace core = mission_planning_core;
using snapshots::Milliseconds;

std::set<std::string> drop_robots(const Mission& job, const MissionCatalog& catalog) {
    std::set<std::string> excluded;
    for (std::size_t i = 0; i < job.steps.size(); ++i) {
        const auto& id = mission_loads::drop_source(job.steps[i]);
        if (id.empty()) continue;
        const auto* source = catalog.drop_source(id);
        if (!source || source->robot_id.empty() || !mission_loads::supplies(*source, job, i, source->finished()))
            throw std::invalid_argument("waiting for drop source " + id);
        excluded.insert(source->robot_id);
    }
    return excluded;
}

} // namespace

core::MissionRequest mission_request(const Mission& job, const traffic_planning_core::TransportNetwork& network,
                                     const requirements::Stations& stations) {
    std::vector<std::string> targets;
    for (const auto& step : job.steps) targets.push_back(step.node_id);
    const auto arrivals = mission_arrivals(network, targets);
    if (!arrivals) throw std::invalid_argument("invalid stop " + std::to_string(arrivals.error().step + 1));

    core::MissionRequest result;
    result.mission_id = job.id;
    result.priority = static_cast<core::MissionPriority>(job.priority);
    if (!job.requested_robot_id.empty()) result.requested_robot_id = job.requested_robot_id;
    result.queued_at = core::QueueTime{Milliseconds{job.created_at_ms}};
    result.confirmed_skips = job.confirmed_skips;
    result.requirements = requirements::read_steps(job, *arrivals, stations);
    return result;
}

namespace {

MissionCatalog::Decisions decisions(const Applied& group, snapshots::ClockSample now, std::uint64_t revision) {
    MissionCatalog::Decisions result{group.source.environment.map_id, revision, now.wall.time_since_epoch().count(), {}, {}};
    for (const auto& binding : group.bindings) {
        const auto& pair = binding.assignment.candidate;
        result.assignments.push_back({pair.mission_id, binding.mission.queued_at.time_since_epoch().count(), pair.robot_id});
    }
    for (const auto& skip : group.queue.skips)
        result.skips.push_back({skip.mission_id, skip.queued_at.time_since_epoch().count(), skip.confirmed_skips});
    return result;
}

runtime::Candidates selected(const Review& review) {
    runtime::Candidates result;
    if (review.selection()) {
        for (const auto& assignment : review.selection()->assignments)
            result.push_back(assignment.candidate);
    }
    return result;
}

} // namespace

Projection project(const traffic_planning_core::PlanningEnvironment& environment,
                   const requirements::Stations& stations, const MissionCatalog& catalog) {
    Projection result;
    result.queue.busy_robots = catalog.busy_robots();
    for (const auto* job : catalog.queued_on(environment.id.map_id)) {
        try {
            const auto excluded = drop_robots(*job, catalog);
            result.queue.missions.push_back(mission_request(*job, environment.network(), stations));
            for (const auto& robot : excluded)
                result.queue.constraints.push_back({job->id, robot, "DROP_SOURCE"});
        } catch (const std::invalid_argument& issue) {
            result.deferred.emplace(job->id, issue.what());
        }
    }
    return result;
}

Deferred synchronize(MapPlanningContext& map, const requirements::Stations& stations,
                     const MissionCatalog& catalog, Commit commit) {
    const auto& environment = map.assignment_environment();
    auto input = project(environment, stations, catalog);
    const auto initial_revision = catalog.revision(environment.id.map_id);
    map.set_queue(std::move(input.queue),
        [&catalog, commit = std::move(commit), id = environment.id, revision = initial_revision]
        (const Applied& group, snapshots::ClockSample now) mutable {
            if (group.source.environment != id || !commit || !commit(decisions(group, now, revision))) return false;
            revision = catalog.revision(id.map_id);
            return true;
        },
        [&catalog](const Binding& binding, MoveKind kind) {
            const auto& pair = binding.assignment.candidate;
            const auto* job = catalog.latest(pair.mission_id);
            if (!job || job->map_id != binding.source.environment.map_id || job->robot_id != pair.robot_id ||
                job->created_at_ms != binding.mission.queued_at.time_since_epoch().count()) return false;
            if (kind == MoveKind::Start)
                return job->state == "ASSIGNED" && !job->current_step && !binding.step.index && binding.step.attempt == 1;
            return job->state == "RUNNING" && job->current_step &&
                   std::cmp_equal(*job->current_step, binding.step.index) && binding.step.index < job->step_states.size() &&
                   job->step_states[binding.step.index].state == "RUNNING" &&
                   job->step_states[binding.step.index].attempts == binding.step.attempt;
        });
    return std::move(input.deferred);
}

runtime::MissionSelection selection(const compass_config::Missions& settings, Milliseconds approach_window,
                                    std::function<void(MapResult<Applied>)> complete) {
    Policy policy{approach_window, settings.assignment_time_limit,
                  settings.protection_after_skips, settings.protection_after_wait};
    return {policy, selected, std::move(complete)};
}

} // namespace fleet_control::planning::assignment
