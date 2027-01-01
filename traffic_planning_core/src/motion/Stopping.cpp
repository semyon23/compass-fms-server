#include "motion/MotionAssessment.hpp"

#include <algorithm>
#include <cmath>

namespace traffic_planning_core::motion {
namespace {

double speed_bound(const AssessmentInput& input, const MotionObservation& sample) {
    return std::max(input.robot.max_speed_mps, sample.speed_mps.value_or(0.));
}

double next_state_distance(const AssessmentInput& input, const MotionObservation& sample,
                           const BaseHorizon& horizon, const RemainingPath& path) {
    if (path.legs.empty()) return 0.;
    const auto node = path.legs.front().length_m;
    if (!horizon.next_state) return node;
    const auto periodic = speed_bound(input, sample) * (horizon.next_state->count() / 1000.);
    return std::min(node, periodic);
}

} // namespace

bool extension_requested(const PlanningState& prior, const MotionObservation& sample, std::size_t base_end) {
    const auto& id = sample.execution.robot_id;
    const auto previous = prior.observations.find(id);
    if (previous == prior.observations.end() || previous->second.execution != sample.execution) {
        return sample.extension_requested;
    }
    const auto open = prior.requested_base_ends.find(id);
    if (open != prior.requested_base_ends.end() && open->second == base_end) return true;
    // Повтор того же State после принятого продления относится к старой границе.
    return sample.extension_requested && sample.sequence > previous->second.sequence;
}

Milliseconds review_time(const AssessmentInput& input, const MotionObservation& sample, double distance,
                         const std::optional<BaseHorizon>& horizon) {
    // Срок будит Control. Само истечение срока не меняет подтверждённый остаток.
    const auto threshold = horizon ? horizon->base_extension_threshold_m : 0.;
    const auto delay = std::floor((distance - threshold) / speed_bound(input, sample) * 1000.L);
    const auto age = input.now - sample.observed_at;
    if (delay <= age.count()) return input.now;
    const auto expiry = std::min(input.execution.max_observation_age, Milliseconds::max() - sample.observed_at);
    if (delay >= expiry.count()) return sample.observed_at + expiry;
    return sample.observed_at + Milliseconds{static_cast<Milliseconds::rep>(delay)};
}

namespace {

bool overlaps_any(const OccupiedArea& area, const std::vector<OccupiedArea>& others) {
    return std::ranges::any_of(others, [&](const auto& other) { return area.overlaps(other); });
}

StopReason position_check(const AssessmentInput& input, const VisitForecast& visit,
                          const std::optional<OccupiedArea>& area,
                          ExitConstraints exits) {
    const auto& node = input.graph.nodes.at(visit.node_id);
    if (node.point.rules.usage == NodeUsage::Transit) return StopReason::Transit;
    if (!node.allows_stop()) return StopReason::StopForbidden;
    const auto& context = input.execution.surroundings;
    if (!area || !context) return StopReason::InsufficientData;
    return holding_position(input.graph, visit.node_id, *area, *context, exits);
}

} // namespace

StopReason holding_position(const TransportNetwork& graph, const std::string& id,
                            const OccupiedArea& area, const StopContext& context, ExitConstraints exits) {
    const auto& node = graph.nodes.at(id);
    if (node.point.rules.usage == NodeUsage::Transit) return StopReason::Transit;
    if (!node.allows_stop()) return StopReason::StopForbidden;
    if (overlaps_any(area, context.occupied)) return StopReason::BlockedPath;
    const auto gap = std::max(exits.minimum_robot_gap_m, node.minimum_gap_m);
    for (const auto& exit : context.required_exits) {
        if (area.overlaps(exit, gap)) return StopReason::RequiredExit;
    }
    for (const auto& exit : exits.exits) {
        if (exit.robot_id == exits.robot_id) continue;
        if (area.overlaps(exit.area, std::max(gap, exit.minimum_gap_m))) return StopReason::RequiredExit;
    }
    for (const auto& [zone_id, zone] : graph.zones) {
        if (zone.kind == ZoneKind::Blocked && area.touches(zone.vertices)) return StopReason::ConflictArea;
    }
    for (const auto& zone : context.no_stop_areas) {
        if (area.touches(zone)) return StopReason::ConflictArea;
    }
    if (graph.obstructs_crossing(node, area)) return StopReason::Junction;
    return StopReason::Candidate;
}

std::expected<void, PlanningError> assess_stops(const AssessmentInput& input, const StopConstraints& constraints,
                                              const RemainingPath& path, MotionAssessment& report) {
    const auto& execution = input.execution;
    const auto& sample = *report.accepted;
    const bool pending = execution.command_pending || constraints.pending_extension;
    auto mandatory = execution.edges.size();
    if (sample.status == MotionStatus::Operating) mandatory = sample.visit;
    for (const auto& operation : execution.operations) mandatory = std::min(mandatory, operation.visit);
    const auto& context = execution.surroundings;
    bool blocked = path.current && context && overlaps_any(*path.current, context->occupied);
    const bool interrupted = sample.status == MotionStatus::Interrupted || sample.status == MotionStatus::Waiting;
    for (auto& visit : report.visits) {
        if (constraints.first_conflict && *constraints.first_conflict <= visit.visit) blocked = true;
        const auto index = visit.visit - sample.visit;
        const auto& area = index == 0 ? path.current : path.legs[index - 1].at_end;
        if (index && context) {
            const auto& leg = path.legs[index - 1];
            if (context->first_blocked_edge == visit.visit - 1 ||
                (leg.swept && overlaps_any(*leg.swept, context->occupied))) blocked = true;
        }
        auto reason = position_check(input, visit, area, constraints.exits);
        if (blocked) {
            reason = StopReason::BlockedPath;
            visit.arrival_at.reset();
            visit.departure_at.reset();
        } else if (visit.visit > mandatory) {
            reason = StopReason::Operation;
        } else if (interrupted && index != 0) {
            reason = StopReason::Interrupted;
        }
        if (visit.visit == execution.base_end) {
            // Старую границу внутри перекрёстка можно продлить до выхода. Повторно её не назначаем.
            const bool leaving = reason == StopReason::Junction;
            report.base_needs_review = reason != StopReason::Candidate && !leaving;
            if (const auto& horizon = constraints.horizon) {
                const auto next = next_state_distance(input, sample, *horizon, path);
                const auto threshold = horizon->base_extension_threshold_m;
                const bool ahead = visit.distance_m > threshold && visit.distance_m > next &&
                                   visit.distance_m - next <= threshold;
                report.base_review = BaseReview{visit.distance_m, next, visit.distance_m <= threshold,
                                                constraints.requested, ahead};
            }
            report.review_at = leaving ? input.now : review_time(input, sample, visit.distance_m, constraints.horizon);
        }
        if (visit.visit > execution.base_end) {
            if (pending) {
                reason = StopReason::PendingCommand;
                visit.arrival_at.reset();
                visit.departure_at.reset();
            } else if (report.base_needs_review && reason == StopReason::Candidate) {
                reason = StopReason::InsufficientData;
            }
        }
        if (reason == StopReason::Candidate) {
            if (visit.visit < execution.base_end) reason = StopReason::AlreadyIssued;
            else report.furthest_stop = visit.visit;
        }
        visit.stop = reason;
    }
    if (report.base_needs_review || pending) report.review_at = input.now;
    report.arrival_at = report.visits.back().arrival_at;
    report.completion_at = report.visits.back().departure_at;
    return {};
}

} // namespace traffic_planning_core::motion
