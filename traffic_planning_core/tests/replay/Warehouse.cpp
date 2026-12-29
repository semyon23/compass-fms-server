#include "Warehouse.hpp"

#include <utility>
#include <stdexcept>

namespace traffic_planning_core::replay {
namespace {

using namespace std::chrono_literals;

// Архив содержит радиус 0,55 м. Квадрат описывает диск, ориентация берётся из State.
GeometryProfile replay_profile() {
    constexpr double r = 0.55;
    const Polygon body{{-r, -r}, {r, -r}, {r, r}, {-r, r}};
    return {"recorded-radius", {body}, {}, {}, {}, true};
}

ExecutionState execution(const Frame& frame, const Trace& trace, Milliseconds max_age) {
    ExecutionState path;
    path.id = {{"map-sh47ao", 10, 1}, trace.robot, std::to_string(trace.mission),
               "s" + std::to_string(trace.step), trace.revision};
    path.origin = trace.nodes.at(0);
    for (std::size_t i = 1; i < trace.nodes.size(); ++i) {
        path.edges.push_back(trace.nodes[i - 1] + "_" + trace.nodes[i]);
    }
    path.base_end = trace.confirmed;
    if (trace.held > trace.confirmed) path.pending_extension = PendingExtension{frame.name + "-" + trace.robot, trace.held};
    path.max_observation_age = max_age;
    path.position_tolerance_m = 0.5;
    path.braking = BrakingProfile{0.5, 0.5, 200ms, 300ms, 0.1};
    path.surroundings.emplace();
    if (!trace.state_line) return path;

    const auto status = trace.driving ? MotionStatus::Moving : MotionStatus::Ready;
    path.observation = MotionObservation{path.id, trace.state_line, frame.time - Milliseconds{trace.age_ms},
        trace.reached, trace.nodes.at(trace.reached), {}, trace.position, trace.speed, status, true, true};
    if (trace.on_edge) path.observation->edge_id = path.edges.at(trace.reached);
    return path;
}

} // namespace

PlanningEnvironment prepare_warehouse() {
    auto env = TrafficPlanner{}.prepare_environment({"map-sh47ao", 10, 1}, warehouse_map(), {replay_profile()});
    if (!env) throw std::runtime_error("Invalid Warehouse v10 fixture");
    return std::move(*env);
}

PlanningSnapshot restore(const Frame& frame, Milliseconds max_age) {
    PlanningSnapshot snapshot{{{"map-sh47ao", 10, 1}, frame.pass}, frame.time, {}};
    for (const auto& trace : frame.robots) {
        auto path = execution(frame, trace, max_age);
        const auto& node = trace.nodes.at(trace.reached);
        GeometryState geometry{"recorded-radius", trace.heading, std::vector<LoadFootprint>{}};
        snapshot.robots.push_back({trace.robot, node, 1., {}, {}, std::move(geometry)});
        if (!trace.state_line) snapshot.recovery[trace.robot] = Reconciliation::MissingHistory;
        if (trace.request_line) {
            snapshot.movements.push_back({path.id.order_id + "-" + path.id.step_id, trace.robot,
                                          trace.nodes.back(), RoutingWindow{frame.time + 120s}});
        }
        snapshot.executions.push_back(std::move(path));
    }
    return snapshot;
}

std::expected<PlanningResult, PlanningError> calculate(const PlanningEnvironment& environment,
                                                       const PlanningSnapshot& snapshot, std::size_t branches) {
    const PlanningState independent;
    // В архиве нет гарантии периодических State на ребре.
    const AdmissionOptions admission{.horizon = BaseHorizon{8.}};
    return TrafficPlanner{}.plan({environment, snapshot, independent, {}, GroupSearchOptions{branches}, admission});
}

std::string_view decision_name(Decision decision) {
    switch (decision) {
    case Decision::Start: return "Start";
    case Decision::Extend: return "Extend";
    case Decision::Reroute: return "Reroute";
    case Decision::Keep: return "Keep";
    case Decision::Wait: return "Wait";
    case Decision::Blocked: return "Blocked";
    case Decision::NoRoute: return "NoRoute";
    case Decision::InsufficientData: return "InsufficientData";
    case Decision::SearchLimitReached: return "SearchLimitReached";
    }
    throw std::logic_error("Unknown decision");
}

std::string_view reason_name(FlowReason reason) {
    switch (reason) {
    case FlowReason::EndOfRoute: return "EndOfRoute";
    case FlowReason::NoStop: return "NoStop";
    case FlowReason::UnsafeBase: return "UnsafeBase";
    case FlowReason::InsufficientData: return "InsufficientData";
    case FlowReason::PendingCommand: return "PendingCommand";
    case FlowReason::Occupied: return "Occupied";
    case FlowReason::Spacing: return "Spacing";
    case FlowReason::Opposing: return "Opposing";
    case FlowReason::Draining: return "Draining";
    case FlowReason::Capacity: return "Capacity";
    case FlowReason::InconsistentFlow: return "InconsistentFlow";
    case FlowReason::RequiredExit: return "RequiredExit";
    case FlowReason::PlanChanged: return "PlanChanged";
    case FlowReason::ScheduledWait: return "ScheduledWait";
    case FlowReason::WaitCycle: return "WaitCycle";
    case FlowReason::CommandLimit: return "CommandLimit";
    case FlowReason::PassageOrder: return "PassageOrder";
    case FlowReason::NoSchedule: return "NoSchedule";
    case FlowReason::BaseSufficient: return "BaseSufficient";
    case FlowReason::TargetDistance: return "TargetDistance";
    case FlowReason::BeforeCrossing: return "BeforeCrossing";
    }
    throw std::logic_error("Unknown flow reason");
}

} // namespace traffic_planning_core::replay
