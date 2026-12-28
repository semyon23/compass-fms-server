#include "../support/PbsFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <array>
#include <cmath>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;
using Times = std::array<Milliseconds, 3>;
using Losses = std::pair<Milliseconds, Milliseconds>;

// На одном перекрёстке три независимых въезда и три выхода.
// Полный перебор не использует граф конфликтов, SIPP или сравнение стоимости из ядра.
Losses reference(const Times& ready, const Times& durations) {
    std::array order{0, 1, 2};
    Losses best{Milliseconds::max(), Milliseconds::max()};
    do {
        Milliseconds available{};
        Losses losses{};
        for (const auto i : order) {
            const auto start = std::max(available, ready[i]);
            const auto wait = start - ready[i];
            losses.first += wait;
            losses.second = std::max(losses.second, wait);
            available = start + durations[i];
        }
        best = std::min(best, losses);
    } while (std::ranges::next_permutation(order).found);
    return best;
}

SippFixture junction(const Times& ready, const Times& durations) {
    SippFixture fleet({.nodes = {{"W", {-6, 0}}, {"E", {6, 0}}, {"S", {0, -6}}, {"N", {0, 6}},
                                 {"SW", {-3, -4}}, {"NE", {3, 4}}},
                       .edges = {{"we", "W", "E"}, {"sn", "S", "N"}, {"diag", "SW", "NE"}}});
    fleet.set_path("R1", "W", {"we"}, 0);
    fleet.set_path("R2", "S", {"sn"}, 0);
    fleet.set_path("R3", "SW", {"diag"}, 0);
    fleet.snapshot.robots[1].geometry->heading_rad = quarter_turn_rad;
    fleet.snapshot.robots[2].geometry->heading_rad = std::atan2(4., 3.);
    const std::array lengths{12., 12., 10.};
    for (std::size_t i = 0; i < ready.size(); ++i) {
        fleet.snapshot.robots[i].max_speed_mps = lengths[i] / std::chrono::duration<double>(durations[i]).count();
        if (ready[i] > 0ms) fleet.snapshot.executions[i].operations.push_back({"load", 0, ready[i]});
    }
    request_move(fleet, "R1", "E");
    request_move(fleet, "R2", "N");
    request_move(fleet, "R3", "NE");
    return fleet;
}

TEST_CASE("PBS matches all six orders for a three-way crossing with different release times", "[pbs][reference]") {
    for (const auto a : {3s, 6s, 12s}) {
        for (const auto b : {4s, 6s, 12s}) {
            for (const auto c : {5s, 10s}) {
                const Times durations{a, b, c};
                for (const Times ready : {Times{}, Times{0s, 1s, 2s}, Times{2s, 0s, 1s}}) {
                    CAPTURE(durations, ready);
                    const auto group = proposal(junction(ready, durations));
                    REQUIRE_FALSE(group.failure);
                    REQUIRE_FALSE(group.limited);
                    REQUIRE(group.routes.size() == 3);
                    CHECK(disjoint(group));
                    CHECK(Losses{group.cost.total_loss, group.cost.worst_loss} == reference(ready, durations));
                    CHECK(group.cost.waiting == group.cost.total_loss);
                    CHECK(group.cost.changed_routes == 0);
                }
            }
        }
    }
}

TEST_CASE("All 64 mission priority triples preserve crossing order and break equal ranks by group cost",
          "[pbs][priority][reference]") {
    const Times travel{12s, 6s, 5s};
    for (int code = 0; code < 64; ++code) {
        auto fleet = junction({}, travel);
        std::array<int, 3> level{code / 16, (code / 4) % 4, code % 4};
        CAPTURE(level);
        for (std::size_t i = 0; i < level.size(); ++i) {
            fleet.snapshot.movements[i].priority = static_cast<MissionPriority>(level[i]);
        }
        std::array order{0, 1, 2};
        std::ranges::sort(order, [&](int a, int b) {
            if (level[a] != level[b]) return level[a] > level[b];
            return travel[a] < travel[b];
        });
        const auto group = proposal(fleet);
        REQUIRE_FALSE(group.failure);
        CHECK_FALSE(group.limited);
        CHECK(disjoint(group));
        Milliseconds available{};
        for (const auto i : order) {
            const auto& route = group.routes.at(fleet.snapshot.movements[i].robot_id);
            CHECK(route.loss == available);
            available += travel[i];
        }
    }
}

TEST_CASE("A later leader forces the dependent crossing to be scheduled again", "[pbs][chain]") {
    auto fleet = junction({}, {12s, 6s, 5s});
    fleet.snapshot.movements[2].timing->latest_arrival = 5s;
    fleet.snapshot.movements[1].timing->latest_arrival = 11s;
    const auto group = proposal(fleet);
    REQUIRE_FALSE(group.failure);
    CHECK(group.routes.at("R3").loss == 0s);
    CHECK(group.routes.at("R2").loss == 5s);
    CHECK(group.routes.at("R1").loss == 11s);
    CHECK(group.cost.total_loss == 16s);
    CHECK(disjoint(group));
}

} // namespace
} // namespace traffic_planning_core::test
