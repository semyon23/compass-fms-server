#pragma once

#include "traffic_planning_core/TrafficPlanner.hpp"

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace traffic_planning_core::replay {

struct Trace {
    std::string robot;
    int mission;
    int step;
    unsigned revision;
    std::size_t state_line; // Ноль, если до отсечки не было согласованного State.
    std::size_t request_line; // Ноль для участника без запроса в этом проходе.
    int age_ms;
    Point position;
    double heading;
    double speed;
    bool driving;
    bool on_edge;
    std::size_t reached;
    std::size_t confirmed;
    std::size_t held;
    std::vector<std::string> nodes;
};

struct Frame {
    std::string name;
    std::uint64_t pass;
    Milliseconds time;
    std::vector<Trace> robots;
};

NetworkDefinition warehouse_map();
const std::vector<Frame>& frames();
PlanningEnvironment prepare_warehouse();
PlanningSnapshot restore(const Frame& frame, Milliseconds max_age);
inline constexpr std::size_t default_branches = 128;
std::expected<PlanningResult, PlanningError> calculate(const PlanningEnvironment& environment,
                                                       const PlanningSnapshot& snapshot,
                                                       std::size_t branches = default_branches);
std::string_view decision_name(Decision decision);
std::string_view reason_name(FlowReason reason);

} // namespace traffic_planning_core::replay
