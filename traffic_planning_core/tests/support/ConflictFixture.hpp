#pragma once

#include "SippFixture.hpp"
#include "conflicts/ConflictDetector.hpp"

namespace traffic_planning_core::test {

using Groups = std::vector<std::vector<std::string>>;

inline const ConflictLink* link_between(const ConflictGraph& graph, const std::string& a, const std::string& b) {
    for (const auto& link : graph.links) {
        if (link.first == a && link.second == b) return &link;
    }
    return nullptr;
}

inline bool contains_kind(const ConflictGraph& graph, ConflictKind kind) {
    return std::ranges::any_of(graph.links, [&](const auto& link) {
        return std::ranges::any_of(link.events, [&](const auto& event) { return event.kind == kind; });
    });
}

inline SippFixture cross_traffic() {
    SippFixture fleet({.nodes = {{"W", {-3, 0}}, {"E", {3, 0}}, {"S", {0, -3}}, {"N", {0, 3}}},
                       .edges = {{"we", "W", "E"}, {"sn", "S", "N"}}});
    fleet.set_path("R1", "W", {"we"}, 0);
    fleet.set_path("R2", "S", {"sn"}, 0);
    fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
    return fleet;
}

} // namespace traffic_planning_core::test
