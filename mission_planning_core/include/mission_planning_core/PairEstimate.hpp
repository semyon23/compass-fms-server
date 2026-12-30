#pragma once

#include "mission_planning_core/AssignmentSnapshot.hpp"

#include <chrono>
#include <compare>
#include <string>
#include <variant>

namespace mission_planning_core {

struct Candidate {
    std::string mission_id;
    std::string robot_id;
    std::string target_id;
    std::string arrival_node_id;

    auto operator<=>(const Candidate&) const = default;
};

enum class EstimateIssue { Unknown, TemporarilyBlocked, NoPathInWindow, SearchLimit };

struct ApproachLowerBound {
    std::chrono::milliseconds time{};
};

struct ApproachCost {
    std::chrono::milliseconds time{}; // Включает ожидание в пути до первой точки.
    double empty_distance_m{};
};

struct PairEstimate {
    SnapshotId source;
    Candidate candidate;
    std::variant<EstimateIssue, ApproachLowerBound, ApproachCost> value{EstimateIssue::Unknown};
};

} // namespace mission_planning_core
