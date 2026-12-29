#pragma once

#include "PbsFixture.hpp"

namespace traffic_planning_core::test {

inline NetworkDefinition exchange_map() {
    return {.nodes = {{"A", {0, 0}}, {"B", {4, 0}}},
            .edges = {{"ab", "A", "B"}, {"ba", "B", "A"}}};
}

inline NetworkDefinition with_pocket() {
    auto map = exchange_map();
    map.nodes.push_back({"P", {0, 3}});
    map.edges.push_back({"ap", "A", "P"});
    map.edges.push_back({"pa", "P", "A"});
    return map;
}

inline SippFixture exchange(NetworkDefinition map = exchange_map()) {
    SippFixture fleet(std::move(map));
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.set_path("R2", "B", {"ba"}, 0);
    request_move(fleet, "R1", "B");
    request_move(fleet, "R2", "A");
    return fleet;
}

inline WaitCycle cycle_of(const SippFixture& fleet, std::size_t branches = 128) {
    return coordinate(fleet, branches).value().waiting.cycles.at(0);
}

inline SippFixture ring() {
    SippFixture fleet({.nodes = {{"A", {0, 0}}, {"B", {6, 0}}, {"C", {3, 5}}},
                       .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"ca", "C", "A"}}});
    fleet.set_path("R1", "A", {"ab"}, 0);
    fleet.set_path("R2", "B", {"bc"}, 0);
    fleet.set_path("R3", "C", {"ca"}, 0);
    return fleet;
}

} // namespace traffic_planning_core::test
