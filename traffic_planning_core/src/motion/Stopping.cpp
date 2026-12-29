#include "motion/MotionAssessment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace traffic_planning_core::motion {
namespace {

long double seconds(Milliseconds duration) {
    return static_cast<long double>(duration.count()) / 1000;
}

// Сначала возможное движение за время от наблюдения до начала торможения.
// Будущий выезд другого робота не уменьшает требуемое расстояние.
long double stopping_distance(long double speed, Milliseconds age, const BrakingProfile& profile) {
    const auto reaction = seconds(age) + seconds(profile.reaction);
    const auto gained = profile.possible_acceleration_mps2 * reaction;
    const auto braking_speed = speed + gained;
    return (speed + gained / 2) * reaction
        + braking_speed * braking_speed / (2.L * profile.guaranteed_deceleration_mps2)
        + profile.reserve_m;
}

struct ExtensionMargin {
    long double speed;
    long double braking;
    long double lead;
};

ExtensionMargin extension_margin(const AssessmentInput& input, const MotionObservation& sample) {
    const auto& profile = *input.execution.braking;
    const long double bound = std::max(input.robot.max_speed_mps, *sample.speed_mps);
    const auto age = input.now - sample.observed_at;
    // Для срока пересмотра берём верхнюю границу скорости, а не среднюю по маршруту.
    return {bound, stopping_distance(bound, age, profile), seconds(profile.extension_lead)};
}

long double extension_distance(const AssessmentInput& input, const MotionObservation& sample,
                               const BaseHorizon& horizon, const RemainingPath& path) {
    const auto [speed, braking, lead] = extension_margin(input, sample);
    // Если нет гарантии State на ребре, следующая возможность продления — в узле.
    const auto until_state = horizon.next_state ? speed * seconds(*horizon.next_state)
        : (path.legs.empty() ? 0.L : path.legs.front().length_m);
    return braking + speed * lead + until_state;
}

} // namespace

bool extension_due(const MotionAssessment& report, std::size_t base_end) {
    if (!report.extension_distance_m) return true;
    const auto& visits = report.visits;
    if (visits.empty() || base_end < visits.front().visit || base_end > visits.back().visit) return false;
    const auto& end = visits.at(base_end - visits.front().visit);
    return end.stop == StopReason::Junction || end.distance_m <= *report.extension_distance_m;
}

Milliseconds review_time(const AssessmentInput& input, const MotionObservation& sample, double distance) {
    const auto [bound, braking, lead] = extension_margin(input, sample);
    const auto delay = std::floor(((distance - braking) / bound - lead) * 1000);
    if (!std::isfinite(delay) || delay <= 0 ||
        delay >= static_cast<long double>((Milliseconds::max() - input.now).count())) return input.now;
    const auto until_stale = input.execution.max_observation_age - (input.now - sample.observed_at);
    return input.now + std::min(until_stale, Milliseconds{static_cast<Milliseconds::rep>(delay)});
}

namespace {

bool overlaps_any(const OccupiedArea& area, const std::vector<OccupiedArea>& others) {
    return std::ranges::any_of(others, [&](const auto& other) { return area.overlaps(other); });
}

StopReason position_check(const AssessmentInput& input, const VisitForecast& visit,
                          const std::optional<OccupiedArea>& area, std::optional<double> braking,
                          ExitConstraints exits) {
    const auto& node = input.graph.nodes.at(visit.node_id);
    if (node.point.rules.usage == NodeUsage::Transit) return StopReason::Transit;
    if (!node.allows_stop()) return StopReason::StopForbidden;
    const auto& context = input.execution.surroundings;
    if (!area || !context || !braking) return StopReason::InsufficientData;
    if (visit.distance_m < *braking) return StopReason::InsufficientDistance;
    return holding_position(input.graph, visit.node_id, *area, *context, exits);
}

} // namespace

StopReason holding_position(const TransportNetwork& graph, const std::string& id,
                            const OccupiedArea& area, const StopContext& context, ExitConstraints exits) {
    const auto& node = graph.nodes.at(id);
    if (node.point.rules.usage == NodeUsage::Transit) return StopReason::Transit;
    if (!node.allows_stop()) return StopReason::StopForbidden;
    if (overlaps_any(area, context.occupied)) return StopReason::BlockedPath;
    if (overlaps_any(area, context.required_exits)) return StopReason::RequiredExit;
    for (const auto& exit : exits.exits) {
        if (exit.robot_id != exits.robot_id && area.overlaps(exit.area)) return StopReason::RequiredExit;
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
    if (sample.speed_mps && execution.braking) {
        const auto distance = stopping_distance(*sample.speed_mps, input.now - sample.observed_at, *execution.braking);
        if (!std::isfinite(distance) || distance > std::numeric_limits<double>::max()) {
            return std::unexpected(PlanningError::RouteOutOfRange);
        }
        report.stopping_distance_m = static_cast<double>(distance);
        if (constraints.horizon) {
            const auto threshold = extension_distance(input, sample, *constraints.horizon, path);
            if (!std::isfinite(threshold) || threshold > std::numeric_limits<double>::max()) {
                return std::unexpected(PlanningError::RouteOutOfRange);
            }
            report.extension_distance_m = static_cast<double>(threshold);
        }
    }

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
        const bool at_rest = index == 0 && sample.speed_mps == 0;
        auto reason = position_check(input, visit, area, at_rest ? std::optional{0.} : report.stopping_distance_m,
                                     constraints.exits);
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
            report.review_at = !leaving && execution.braking && sample.speed_mps
                ? review_time(input, sample, visit.distance_m) : input.now;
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
