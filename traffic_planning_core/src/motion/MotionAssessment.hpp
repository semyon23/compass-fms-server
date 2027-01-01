#pragma once

#include "traffic_planning_core/PlanningRequest.hpp"
#include "traffic_planning_core/PlanningResult.hpp"

#include <expected>
#include <span>
#include <string_view>

namespace traffic_planning_core::motion {

struct Progress {
    MotionObservation sample;
    double offset_m{};
};

struct Leg {
    double length_m{};
    double speed_mps{};
    std::optional<OccupiedArea> swept{};
    std::optional<OccupiedArea> at_end{};
    double heading_rad{};
};

struct RemainingPath {
    std::optional<OccupiedArea> current{};
    std::vector<Leg> legs;
};

struct AssessmentInput {
    const TransportNetwork& graph;
    const ExecutionState& execution;
    const RobotState& robot;
    Milliseconds now;
    const GeometryProfile* profile{};
};

std::expected<void, PlanningError> validate_execution(const AssessmentInput& input);

std::expected<Progress, MotionIssue> locate(const AssessmentInput& input, const PlanningState& state);

std::expected<MotionAssessment, PlanningError> forecast(const AssessmentInput& input,
                                                       const Progress& progress, const RemainingPath& path);

struct ExitConstraints {
    std::string_view robot_id;
    std::span<const RequiredExit> exits;
    double minimum_robot_gap_m{};
};

struct StopConstraints {
    std::optional<std::size_t> first_conflict{};
    bool pending_extension{};
    ExitConstraints exits{};
    std::optional<BaseHorizon> horizon{};
    bool requested{};
};

StopReason holding_position(const TransportNetwork& graph, const std::string& id,
                            const OccupiedArea& area, const StopContext& context, ExitConstraints exits);

std::expected<void, PlanningError> assess_stops(const AssessmentInput& input, const StopConstraints& constraints,
                                              const RemainingPath& path, MotionAssessment& report);

Milliseconds review_time(const AssessmentInput& input, const MotionObservation& sample, double distance,
                         const std::optional<BaseHorizon>& horizon);

bool extension_requested(const PlanningState& prior, const MotionObservation& sample, std::size_t base_end);

double effective_speed(double robot_limit, const NetworkEdge& record, double area_limit);
std::optional<Milliseconds> travel_duration(long double seconds);

} // namespace traffic_planning_core::motion
