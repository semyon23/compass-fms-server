#include "../support/ConflictFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <bit>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

constexpr unsigned count = 5;
using Matrix = std::array<std::array<bool, count>, count>;

std::string id(unsigned i) { return "R" + std::to_string(i); }

// Независимая проверка достижимости через все возможные промежуточные вершины.
Groups reference(Matrix connected) {
    for (unsigned k = 0; k < count; ++k) {
        for (unsigned i = 0; i < count; ++i) {
            for (unsigned j = 0; j < count; ++j) {
                if (connected[i][k] && connected[k][j]) connected[i][j] = true;
            }
        }
    }
    Groups result;
    std::array<bool, count> assigned{};
    for (unsigned i = 0; i < count; ++i) {
        if (assigned[i]) continue;
        auto& group = result.emplace_back();
        for (unsigned j = i; j < count; ++j) {
            if (i == j || connected[i][j]) {
                assigned[j] = true;
                group.push_back(id(j));
            }
        }
    }
    return result;
}

TEST_CASE("All five-robot interaction graphs agree with independent reachability", "[conflicts][reference]") {
    constexpr auto edge_count = count * (count - 1) / 2;
    ReservationTable base;
    for (unsigned i = 0; i < count; ++i) {
        auto& robot = base.robots[id(i)];
        robot.unbounded = false;
        robot.planned.push_back({location(2 * i), TimeWindow{1s, 2s}});
    }
    for (unsigned mask = 0; mask < (1u << edge_count); ++mask) {
        CAPTURE(mask);
        auto table = base;
        Matrix direct{};
        unsigned bit = 0;
        for (unsigned i = 0; i < count; ++i) {
            for (unsigned j = i + 1; j < count; ++j, ++bit) {
                if (!(mask & (1u << bit))) continue;
                direct[i][j] = direct[j][i] = true;
                const ConflictZoneUse shared{std::to_string(bit)};
                for (auto robot : {i, j}) {
                    table.robots.at(id(robot)).planned.front().space.resources.emplace_back(shared);
                }
            }
        }
        const auto graph = conflicts::detect(table, 0ms, {});
        REQUIRE(graph.groups == reference(direct));
        REQUIRE(graph.links.size() == static_cast<std::size_t>(std::popcount(mask)));
        for (unsigned i = 0; i < count; ++i) {
            for (unsigned j = i + 1; j < count; ++j) {
                CHECK((link_between(graph, id(i), id(j)) != nullptr) == direct[i][j]);
            }
            const auto teammate = (i + 1) % count;
            std::array members{id(i), id(teammate)};
            std::ranges::sort(members);
            std::optional<std::string> expected;
            for (unsigned j = 0; j < count; ++j) {
                if (j != teammate && direct[i][j]) {
                    expected = id(j);
                    break;
                }
            }
            CHECK(conflicts::first_external_dependency(table, 0ms, {}, {}, id(i), members) == expected);
        }
    }
}

TEST_CASE("A chain larger than six robots stays connected without adding indirect links", "[conflicts]") {
    ReservationTable table;
    for (unsigned i = 0; i < 32; ++i) {
        auto& robot = table.robots[id(i)];
        robot.unbounded = false;
        robot.occupancy.emplace(location(0.7 * i), 0ms, true);
    }
    const auto graph = conflicts::detect(table, 0ms, {});
    REQUIRE(graph.groups.size() == 1);
    CHECK(graph.groups.front().size() == 32);
    CHECK(graph.links.size() == 31);
    CHECK_FALSE(link_between(graph, "R0", "R31"));
}

} // namespace
} // namespace traffic_planning_core::test
