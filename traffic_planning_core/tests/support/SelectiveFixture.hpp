#pragma once

#include "CycleFixture.hpp"
#include "FlowFixture.hpp"

namespace traffic_planning_core::test {

// R2 ждёт B за R1, R3 ждёт A за R2. У R7 отдельная траектория через B без общего узла.
inline FlowFixture selective_fleet(int count) {
    NetworkDefinition map{.nodes = {{"D", {-8, 0}}, {"A", {-4, 0}}, {"B", {0, 0}}, {"C", {4, 0}},
                                    {"X", {0, -4}}, {"Y", {0, 4}}, {"E", {3, 3}}},
                          .edges = {{"DA", "D", "A"}, {"AB", "A", "B"}, {"BC", "B", "C"}, {"XY", "X", "Y"},
                                    {"BE", "B", "E"}}};
    for (int i = 4; i <= count; ++i) {
        if (i == 7) continue;
        const auto id = std::to_string(i);
        const auto y = 4. * i;
        map.nodes.push_back({"P" + id, {0, y}});
        map.nodes.push_back({"Q" + id, {6, y}});
        map.nodes.push_back({"T" + id, {12, y}});
        map.edges.push_back({"in" + id, "P" + id, "Q" + id});
        map.edges.push_back({"out" + id, "Q" + id, "T" + id});
    }
    FlowFixture fleet(std::move(map));
    fleet.set_path("R1", "B", {"BC"}, 1);
    fleet.set_path("R2", "A", {"AB", "BE"}, 0);
    fleet.set_path("R3", "D", {"DA"}, 0);
    for (int i = 4; i <= count; ++i) {
        if (i == 7) {
            fleet.set_path("R7", "X", {"XY"}, 0);
            fleet.snapshot.robots.back().geometry->heading_rad = quarter_turn_rad;
        } else {
            const auto id = std::to_string(i);
            fleet.set_path("R" + id, "P" + id, {"in" + id, "out" + id}, 1);
        }
    }
    return fleet;
}

} // namespace traffic_planning_core::test
