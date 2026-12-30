#include "reservations/Protection.hpp"
#include "motion/Continuation.hpp"
#include "reservations/Resources.hpp"
#include "geometry/Polygon.hpp"
#include "state/Reconnection.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace traffic_planning_core::reservations {
namespace {

bool retired(const PlanningSnapshot& snapshot, const ExecutionId& execution) {
    return std::ranges::find(snapshot.retired, execution) != snapshot.retired.end();
}

bool preserves_prefix(const ExecutionState& execution, const ProtectedRoute& prior) {
    const auto count = execution.rejected_extension_id ? prior.base_end : prior.edges.size();
    if (execution.base_end < prior.base_end || execution.origin != prior.origin ||
        count > execution.edges.size() || count > prior.edges.size()) return false;
    if (!std::equal(prior.edges.begin(), prior.edges.begin() + count, execution.edges.begin())) return false;
    for (const auto& [visit, station] : prior.stations) {
        if (visit > count) continue;
        const auto entry = execution.station_visits.find(visit);
        if (entry == execution.station_visits.end() || entry->second != station) return false;
    }
    return true;
}

std::expected<ProtectedRoute, PlanningError> protected_route(const TransportNetwork& graph,
    const ExecutionState& execution, const ProtectedRoute* prior) {
    const auto invalid = std::unexpected(PlanningError::InvalidReservation);
    const auto mismatch = std::unexpected(PlanningError::UnreconciledExecution);
    auto pending = execution.pending_extension;
    if (pending && (pending->command_id.empty() || pending->end_visit <= execution.base_end ||
                    pending->end_visit > execution.edges.size())) return invalid;
    if (execution.rejected_extension_id) {
        if (!prior || execution.rejected_extension_id->empty() ||
            prior->execution != execution.id || execution.base_end != prior->base_end ||
            pending || execution.command_pending) return mismatch;
        const auto& id = *execution.rejected_extension_id;
        if (prior->pending ? prior->pending->command_id != id : prior->rejected_command != id) return mismatch;
    }
    if (prior) {
        if (pending && prior->rejected_command == pending->command_id) return mismatch;
        if (!preserves_prefix(execution, *prior)) return mismatch;
        // Пропавший из снимка ответ не доказывает, что робот не получил продление.
        if (prior->pending && !execution.rejected_extension_id && execution.base_end < prior->pending->end_visit) {
            if (pending && *pending != *prior->pending) return mismatch;
            pending = prior->pending;
        }
    }
    if (!pending && execution.command_pending && execution.base_end < execution.edges.size()) {
        pending = PendingExtension{{}, execution.edges.size()};
    }
    const auto end = pending ? pending->end_visit : execution.base_end;
    ProtectedRoute result{execution.id, execution.origin, {execution.edges.begin(), execution.edges.begin() + end},
                          execution.base_end, pending};
    result.rejected_command = execution.rejected_extension_id;
    if (!result.rejected_command && prior) result.rejected_command = prior->rejected_command;
    for (const auto& [visit, station] : execution.station_visits) {
        if (visit > execution.edges.size()) return invalid;
        const auto& node = visit == 0 ? execution.origin : graph.edges.at(execution.edges[visit - 1]).edge.to;
        if (!valid_station(graph, station, node)) return invalid;
        if (visit <= end) result.stations.emplace(visit, station);
    }
    return result;
}

void add_space(RobotReservations& records, ReservationSpace space) {
    const auto& route = *records.route;
    if (space.visit <= route.base_end) {
        records.committed.push_back({space});
    } else if (route.pending && space.visit <= route.pending->end_visit) {
        records.committed.push_back({space, route.pending->command_id});
    }
    records.planned.push_back({std::move(space)});
}

void protect_remaining(RobotReservations& records, const Resources& resources,
                       const ExecutionState& execution, const Estimate& estimate) {
    const auto& progress = *estimate.report.accepted;
    const auto& path = estimate.path;
    records.occupancy = Occupancy{resources.current(execution, progress, *path.current), progress.observed_at, true};
    records.unbounded = false;
    records.committed.clear();
    if (!progress.edge_id) add_space(records, resources.node(execution, progress.visit, *path.current));
    for (std::size_t i = 0; i < path.legs.size(); ++i) {
        const auto index = progress.visit + i;
        add_space(records, resources.lane(execution, index, *path.legs[i].swept));
        add_space(records, resources.node(execution, index + 1, *path.legs[i].at_end));
    }
}

std::expected<void, PlanningError> protect_execution(RobotReservations& records, const PlanningRequest& request,
    const Resources& resources, const ExecutionState& execution, const Estimate& estimate) {
    const auto& sample = estimate.report.accepted;
    const auto* prior = records.route ? &*records.route : nullptr;
    if (prior && !prior->execution.same_step(execution.id)) {
        if (!retired(request.snapshot, prior->execution) || !sample || !estimate.path.current) {
            return std::unexpected(PlanningError::UnreconciledExecution);
        }
        prior = nullptr;
    }
    if (prior && prior->execution.revision > execution.id.revision) {
        if (!sample) return {};
        return std::unexpected(PlanningError::UnreconciledExecution);
    }
    auto route = protected_route(request.environment.network(), execution, prior);
    if (!route) return std::unexpected(route.error());
    if (!sample || !estimate.path.current) {
        // Без достоверной позы не сокращаем ранее защищённое пространство.
        // Если права расширились вне известной геометрии, закрываем зависимые проверки.
        if (!prior || route->edges.size() > prior->edges.size() || !records.occupancy ||
            (!execution.rejected_extension_id && route->stations != prior->stations)) records.unbounded = true;
        if (execution.rejected_extension_id) {
            std::erase_if(records.committed, [&](const auto& claim) {
                return claim.pending_command == execution.rejected_extension_id;
            });
        }
        for (auto& claim : records.committed) {
            if (claim.space.visit <= route->base_end) claim.pending_command.reset();
        }
        records.route = std::move(*route);
        return {};
    }
    if (records.occupancy && sample->observed_at < records.occupancy->observed_at) {
        return std::unexpected(PlanningError::UnreconciledExecution);
    }
    const auto previous = request.state.observations.find(execution.id.robot_id);
    if (records.occupancy && previous != request.state.observations.end() && previous->second == *sample &&
        records.occupancy->space.area != *estimate.path.current) {
        return std::unexpected(PlanningError::UnreconciledExecution);
    }
    records.route = std::move(*route);
    protect_remaining(records, resources, execution, estimate);
    return {};
}

std::expected<void, PlanningError> protect_stationary(RobotReservations& records, const PlanningRequest& request,
                                                      const Resources& resources, const RobotState& robot) {
    if (!robot.stationary || !state::confirmed_parking(request, robot.robot_id, *robot.stationary)) return {};
    auto fact = *robot.stationary;
    const auto& graph = request.environment.network();
    const auto now = request.snapshot.now;
    const auto invalid = std::unexpected(PlanningError::InvalidReservation);
    if (!graph.nodes.contains(robot.node_id) || fact.observed_at.count() < 0 || fact.observed_at > now ||
        fact.max_age.count() < 0 || (fact.station_id && !valid_station(graph, *fact.station_id, robot.node_id))) {
        return invalid;
    }
    bool repeated = false;
    if (records.occupancy) {
        const auto& previous = *records.occupancy;
        if (fact.observed_at < previous.observed_at) return {};
        if (previous.stationary) {
            const auto& old = *previous.stationary;
            if (fact.sequence < old.sequence) return {};
            if (fact.sequence == old.sequence) {
                fact.observed_at = old.observed_at;
                if (fact != old) return invalid;
                repeated = true;
            }
        }
    }
    if (now - fact.observed_at > fact.max_age) return {};
    if (records.route && !retired(request.snapshot, records.route->execution)) {
        return std::unexpected(PlanningError::UnreconciledExecution);
    }
    if (!robot.geometry) return std::unexpected(PlanningError::UnknownProfile);
    const auto& profiles = request.environment.profiles();
    const auto profile = profiles.find(robot.geometry->profile_id);
    if (profile == profiles.end()) return std::unexpected(PlanningError::UnknownProfile);
    const auto footprint = make_footprint(profile->second, *robot.geometry);
    if (!footprint) {
        return std::unexpected(footprint.error() == GeometryError::UnknownLoad
            ? PlanningError::UnknownLoad : PlanningError::InvalidGeometry);
    }
    const auto area = occupy(*footprint, {fact.position, *robot.geometry->heading_rad});
    if (!area) return std::unexpected(PlanningError::InvalidGeometry);
    auto space = resources.stationary(robot, *area);
    if (repeated && records.occupancy->space != space) return invalid;
    records = {};
    records.unbounded = false;
    records.occupancy = Occupancy{std::move(space), fact.observed_at, true, fact};
    return {};
}

} // namespace

std::expected<ReservationTable, PlanningError> collect(const PlanningRequest& request,
                                                       std::span<const Estimate> estimates) {
    const auto& snapshot = request.snapshot;
    if (snapshot.now.count() < 0) return std::unexpected(PlanningError::InvalidMotionLimits);
    for (const auto& [id, polygon] : snapshot.conflict_zones) {
        if (id.empty() || !geometry::simple_polygon(polygon)) return std::unexpected(PlanningError::InvalidReservation);
    }
    const Resources resources(request.environment.network(), snapshot);
    ReservationTable table;
    for (const auto& [id, previous] : request.state.reservations.robots) {
        auto& records = table.robots[id];
        records.route = previous.route;
        records.committed = previous.committed;
        records.occupancy = previous.occupancy;
        records.unbounded = previous.unbounded;
        if (records.occupancy) {
            records.occupancy->confirmed = false;
            resources.refresh(records.occupancy->space);
        }
        for (auto& claim : records.committed) resources.refresh(claim.space);
    }
    std::set<std::string> active;
    for (std::size_t i = 0; i < estimates.size(); ++i) {
        const auto& execution = snapshot.executions[i];
        const auto& id = execution.id.robot_id;
        active.insert(id);
        auto result = protect_execution(table.robots[id], request, resources, execution, estimates[i]);
        if (!result) return std::unexpected(result.error());
    }
    std::set<std::string> seen;
    for (const auto& robot : snapshot.robots) {
        if (robot.robot_id.empty()) return std::unexpected(PlanningError::UnknownRobot);
        if (!seen.insert(robot.robot_id).second) return std::unexpected(PlanningError::DuplicateRobot);
        if (active.contains(robot.robot_id)) {
            if (robot.stationary) return std::unexpected(PlanningError::InvalidReservation);
            continue;
        }
        auto result = protect_stationary(table.robots[robot.robot_id], request, resources, robot);
        if (!result) return std::unexpected(result.error());
    }
    const auto valid_exit = [](const RequiredExit& exit) {
        return !exit.area.empty() && std::isfinite(exit.minimum_gap_m) && exit.minimum_gap_m >= 0;
    };
    if (!std::ranges::all_of(request.state.returns, valid_exit)) {
        return std::unexpected(PlanningError::InvalidReservation);
    }
    for (const auto& exit : snapshot.required_exits) {
        if (!valid_exit(exit) || !table.robots.contains(exit.robot_id)) {
            return std::unexpected(PlanningError::InvalidReservation);
        }
    }
    resources.protect_overhangs(table);
    return table;
}

std::optional<RequiredExit> return_after(const PlanningRequest& request, const ExecutionState& path,
                                         const motion::RemainingPath& geometry, std::size_t start, std::size_t end) {
    const auto& graph = request.environment.network();
    if (!motion::returns_on_lane(graph, path, end)) return {};

    // Учитываем только известный возврат до первой разрешённой остановки после разворота.
    OccupiedArea passage;
    double minimum_gap = 0.;
    for (auto edge = end; edge < path.edges.size(); ++edge) {
        const auto& leg = geometry.legs.at(edge - start);
        if (!leg.swept || !leg.at_end) break;
        passage.append(*leg.swept);
        passage.append(*leg.at_end);
        const auto& link = graph.edges.at(path.edges[edge]);
        const auto& target = link.edge.to;
        minimum_gap = std::max(minimum_gap, graph.nodes.at(target).minimum_gap_m);
        if (!path.surroundings) continue;
        const auto reason = motion::holding_position(graph, target, *leg.at_end, *path.surroundings,
                                                    {path.id.robot_id, request.snapshot.required_exits,
                                                     request.snapshot.minimum_robot_gap_m});
        if (reason != StopReason::Candidate) continue;
        const auto& zones = request.snapshot.conflict_zones;
        if (std::ranges::none_of(zones, [&](const auto& zone) { return leg.at_end->touches(zone.second); })) break;
    }
    if (passage.empty()) return {};
    return RequiredExit{path.id.robot_id, end + 1, std::move(passage), minimum_gap};
}

std::optional<FirstBlocker> first_blocker(const ReservationTable& table, const std::string& robot_id) {
    const auto& records = table.robots.at(robot_id);
    if (records.occupancy) {
        if (auto conflict = table.blocker(robot_id, records.occupancy->space)) return FirstBlocker{*conflict, {}};
    }
    for (std::size_t i = 0; i < records.planned.size(); ++i) {
        if (auto conflict = table.blocker(robot_id, records.planned[i].space)) return FirstBlocker{*conflict, i};
    }
    return std::nullopt;
}

void update_intervals(RobotReservations& records, const MotionAssessment& report, Milliseconds now) {
    if (report.visits.empty()) return;
    const auto first = report.visits.front().visit;
    for (auto& plan : records.planned) {
        const auto index = plan.space.visit - first;
        const auto& visit = report.visits.at(index);
        const bool lane = std::ranges::any_of(plan.space.resources, [](const auto& resource) {
            return std::holds_alternative<LaneUse>(resource);
        });
        const auto start = lane ? (index == 0 ? std::optional{now} : report.visits[index - 1].departure_at)
                                : visit.arrival_at;
        if (!start) continue;
        auto end = lane ? visit.arrival_at : visit.departure_at;
        if (!lane && index + 1 == report.visits.size()) end.reset();
        if (end && *end <= *start) {
            end = *start == Milliseconds::max() ? std::nullopt : std::optional{*start + Milliseconds{1}};
        }
        plan.interval = TimeWindow{*start, end};
    }
}

} // namespace traffic_planning_core::reservations
