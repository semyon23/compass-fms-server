#include "motion/MotionAssessment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace traffic_planning_core::motion {

double effective_speed(double robot_limit, const NetworkEdge& record, double area_limit) {
    return std::min({robot_limit, record.edge.max_speed.value_or(robot_limit),
                     record.zone_speed_limit.value_or(robot_limit), area_limit});
}

std::optional<Milliseconds> travel_duration(long double seconds) {
    const auto value = std::round(seconds * 1000);
    if (!std::isfinite(value) || seconds < 0 || value >= static_cast<long double>(Milliseconds::max().count())) {
        return std::nullopt;
    }
    return Milliseconds{static_cast<Milliseconds::rep>(seconds == 0 ? 0 : std::max(1.L, value))};
}

namespace {

struct Schedule {
    long double driving_seconds{};
    std::optional<Milliseconds> origin;

    std::expected<std::optional<Milliseconds>, PlanningError> time() const {
        if (!origin) return std::nullopt;
        const auto drive = travel_duration(driving_seconds);
        if (!drive || *drive > Milliseconds::max() - *origin) return std::unexpected(PlanningError::RouteOutOfRange);
        return *origin + *drive;
    }

    std::expected<void, PlanningError> delay(const Operation& operation, Milliseconds now) {
        if (!origin) return {};
        const auto elapsed = operation.started_at ? now - *operation.started_at : Milliseconds{};
        if (!operation.duration || (operation.started_at && elapsed >= *operation.duration)) {
            origin.reset();
            return {};
        }
        const auto remaining = *operation.duration - elapsed;
        if (remaining > Milliseconds::max() - *origin) return std::unexpected(PlanningError::RouteOutOfRange);
        *origin += remaining;
        return {};
    }
};

bool valid_operations(const ExecutionState& execution, const MotionObservation& sample) {
    bool active = false;
    for (const auto& operation : execution.operations) {
        if (operation.visit < sample.visit || (operation.visit == sample.visit && sample.edge_id)) return false;
        if (operation.started_at) {
            if (active || operation.visit != sample.visit || *operation.started_at > sample.observed_at) return false;
            active = true;
        }
    }
    return !active || sample.status == MotionStatus::Operating || sample.status == MotionStatus::Interrupted;
}

} // namespace

std::expected<MotionAssessment, PlanningError> forecast(const AssessmentInput& input,
                                                       const Progress& progress, const RemainingPath& path) {
    const auto& sample = progress.sample;
    const auto& execution = input.execution;
    if (!valid_operations(execution, sample)) return std::unexpected(PlanningError::InvalidExecution);
    MotionAssessment report;
    report.execution = execution.id;
    report.accepted = sample;
    report.edge_progress_m = progress.offset_m;
    Schedule schedule{0, input.now};
    const bool waiting = sample.status == MotionStatus::Waiting || sample.status == MotionStatus::Interrupted;
    long double distance = 0;
    for (std::size_t i = 0; i <= path.legs.size(); ++i) {
        if (i > 0) {
            const auto& leg = path.legs[i - 1];
            distance += leg.length_m;
            schedule.driving_seconds += static_cast<long double>(leg.length_m) / leg.speed_mps;
            if (distance > std::numeric_limits<double>::max()) return std::unexpected(PlanningError::RouteOutOfRange);
        } else if (sample.edge_id) {
            if (waiting) schedule.origin.reset();
            continue;
        }
        const auto visit = sample.visit + i;
        const auto& node = visit == 0 ? execution.origin : input.graph.edges.at(execution.edges[visit - 1]).edge.to;
        const auto arrival = schedule.time();
        if (!arrival) return std::unexpected(arrival.error());
        bool active = false;
        for (const auto& operation : execution.operations) {
            if (operation.visit != visit) continue;
            if (operation.started_at) active = true;
            if (auto result = schedule.delay(operation, input.now); !result) return std::unexpected(result.error());
        }
        if (i == 0 && (waiting || (sample.status == MotionStatus::Operating && !active))) schedule.origin.reset();
        const auto departure = schedule.time();
        if (!departure) return std::unexpected(departure.error());
        report.visits.push_back({visit, node, static_cast<double>(distance), *arrival, *departure});
    }
    report.remaining_m = static_cast<double>(distance);
    report.travel_time = travel_duration(schedule.driving_seconds);
    if (!report.travel_time) return std::unexpected(PlanningError::RouteOutOfRange);
    report.arrival_at = report.visits.back().arrival_at;
    report.completion_at = report.visits.back().departure_at;
    return report;
}

} // namespace traffic_planning_core::motion
