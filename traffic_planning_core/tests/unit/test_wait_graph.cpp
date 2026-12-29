#include "coordination/deadlocks/WaitGraph.hpp"

#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <array>

namespace traffic_planning_core::test {
namespace {

WaitDependency waits(int from, int to) {
    return {{std::to_string(from), 1, true, "lane"}, std::to_string(to), 0, WaitReason::Occupied, {}};
}

TEST_CASE("The wait graph separates independent cycles from their incoming chains", "[deadlock]") {
    std::vector edges{waits(0, 1), waits(1, 2), waits(2, 1), waits(2, 3), waits(3, 4), waits(4, 3),
                      waits(3, 4), waits(5, 5)};
    const std::vector<deadlocks::Component> expected{{"1", "2"}, {"3", "4"}};
    CHECK(deadlocks::cycles(edges) == expected);
    std::ranges::reverse(edges);
    CHECK(deadlocks::cycles(edges) == expected);
}

TEST_CASE("Every directed graph on four robots matches mutual reachability", "[deadlock]") {
    for (int mask = 0; mask < 4096; ++mask) {
        std::array<std::array<bool, 4>, 4> reach{};
        std::vector<WaitDependency> edges;
        int bit = 0;
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                if (i == j || !(mask & (1 << bit++))) continue;
                edges.push_back(waits(i, j));
                reach[i][j] = true;
            }
        }
        for (int k = 0; k < 4; ++k)
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 4; ++j)
                    reach[i][j] |= reach[i][k] && reach[k][j];
        std::vector<deadlocks::Component> expected;
        for (int i = 0; i < 4; ++i) {
            deadlocks::Component component;
            for (int j = 0; j < 4; ++j) {
                if (reach[i][j] && reach[j][i]) component.push_back(std::to_string(j));
            }
            if (!component.empty() && component.front() == std::to_string(i)) expected.push_back(component);
        }
        CAPTURE(mask);
        REQUIRE(deadlocks::cycles(edges) == expected);
    }
}

} // namespace
} // namespace traffic_planning_core::test
