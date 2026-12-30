#include "AssignmentCase.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <set>
#include <compare>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

using Triple = std::array<int, 3>;
using Matrix = std::array<Triple, 3>;

struct Example {
    Matrix seconds;
    Matrix meters;
    Triple order; // Индексы миссий в очереди.
    Triple rank;  // Ранг каждой миссии, независимо от порядка.
};

// Оценка полного распределения без графа, весов и кода QueuePolicy.
struct Score {
    Triple missed_by_rank{};
    int seconds{};
    int meters{};
    Triple missed_in_order{};
    Triple robots_in_order{};

    auto operator<=>(const Score&) const = default;
};

std::optional<Score> evaluate(const Example& table, int mask, const Triple& choices) {
    Score score;
    int used = 0;
    for (int i = 0; i < 3; ++i) {
        const int mission = table.order[i];
        const int robot = choices[mission];
        if (robot == -1) {
            ++score.missed_by_rank[table.rank[mission]];
            score.missed_in_order[i] = 1;
            continue;
        }
        if (!(mask & (1 << (mission * 3 + robot))) || (used & (1 << robot))) return {};
        used |= 1 << robot;
        score.seconds += table.seconds[mission][robot];
        score.meters += table.meters[mission][robot];
        score.robots_in_order[i] = robot;
    }
    return score;
}

Triple exhaustive(const Example& table, int mask) {
    std::optional<Score> best;
    Triple answer{};
    for (int a = -1; a < 3; ++a) {
        for (int b = -1; b < 3; ++b) {
            for (int c = -1; c < 3; ++c) {
                const Triple choices{a, b, c};
                const auto score = evaluate(table, mask, choices);
                if (score && (!best || *score < *best)) {
                    answer = choices;
                    best = score;
                }
            }
        }
    }
    return answer;
}

TEST_CASE("All three-by-three availability graphs agree with exhaustive assignment", "[assignment][reference]") {
    AssignmentCase data(3, 3);
    Example example{
        {{{3, 2, 1}, {2, 3, 2}, {1, 0, 1}}},
        {{{1, 4, 2}, {2, 4, 1}, {4, 3, 2}}},
        {0, 1, 2}, {0, 0, 0}
    };
    SECTION("same rank with time and distance differences") {}
    SECTION("all costs equal") {
        example.seconds = {};
        example.meters = {};
    }
    SECTION("one critical and two ordinary missions") {
        data.mission(3).priority = MissionPriority::Critical;
        example.order = {2, 0, 1};
        example.rank = {1, 1, 0};
    }
    SECTION("protection moves the oldest low priority job above high") {
        data.snapshot.calculation_time = QueueTime{61s};
        data.mission(1).priority = MissionPriority::High;
        data.mission(1).queued_at = QueueTime{60s};
        data.mission(2).priority = MissionPriority::Low;
        data.mission(3).queued_at = QueueTime{1s};
        example.order = {1, 2, 0};
        example.rank = {2, 0, 1};
    }

    for (int mask = 0; mask < 512; ++mask) {
        CAPTURE(mask);
        data.estimates.clear();
        for (int m = 0; m < 3; ++m) {
            for (int r = 0; r < 3; ++r) {
                auto& estimate = data.route(m + 1, r + 1, example.seconds[m][r] * 1s, example.meters[m][r]);
                if (!(mask & (1 << (m * 3 + r)))) estimate.value = EstimateIssue::NoPathInWindow;
            }
        }
        const auto result = data.solve();
        REQUIRE(result.status == AssignmentStatus::Complete);
        REQUIRE(result.assignments.size() + result.waiting.size() == 3);
        Triple actual{-1, -1, -1};
        for (const auto& pair : result.assignments) {
            const auto m = pair.candidate.mission_id.at(1) - '1';
            actual.at(m) = pair.candidate.robot_id.at(1) - '1';
        }
        REQUIRE(actual == exhaustive(example, mask));
    }
}

TEST_CASE("The agreed four-job example chooses 34 seconds over 36 seconds", "[assignment][reference]") {
    AssignmentCase data(4, 4);
    const std::array times{2s, 3s, 4s, 25s};
    for (int m = 1; m <= 4; ++m) {
        for (int r = 1; r <= 4; ++r) {
            auto& estimate = data.route(m, r, r == m ? times[m - 1] : 9s);
            if (r != m && r != m % 4 + 1) estimate.value = EstimateIssue::NoPathInWindow;
        }
    }
    const auto result = data.solve();
    CHECK(pairs(result) == std::vector<std::string>{"M1/R1", "M2/R2", "M3/R3", "M4/R4"});
    auto total = 0ms;
    for (const auto& pair : result.assignments) total += pair.approach.time;
    CHECK(total == 34s);
}

std::chrono::milliseconds sequential_time(const AssignmentCase& data) {
    std::set<std::string> used;
    auto total = 0ms;
    for (const auto& mission : data.snapshot.missions) {
        const PairEstimate* best = nullptr;
        for (const auto& estimate : data.estimates) {
            const auto& pair = estimate.candidate;
            if (pair.mission_id != mission.mission_id || used.contains(pair.robot_id)) continue;
            if (!best || std::get<ApproachCost>(estimate.value).time < std::get<ApproachCost>(best->value).time)
                best = &estimate;
        }
        REQUIRE(best);
        used.insert(best->candidate.robot_id);
        total += std::get<ApproachCost>(best->value).time;
    }
    return total;
}

TEST_CASE("Twenty jobs on thirty robots improve on sequential nearest-first using the same costs", "[assignment][reference]") {
    AssignmentCase data(20, 30);
    for (int m = 1; m <= 20; ++m) {
        for (int r = 1; r <= 30; ++r) {
            auto time = m == r ? 1s : 90s;
            if (m == 1 && r == 2) time = 4s;
            if (m == 2 && r == 1) time = 2s;
            if (m == 2 && r == 2) time = 40s;
            data.route(m, r, time);
        }
    }
    REQUIRE(data.estimates.size() == 600);
    CHECK(sequential_time(data) == 59s);
    const auto result = data.solve();
    REQUIRE(result.assignments.size() == 20);
    CHECK(result.waiting.empty());
    std::set<std::string> missions, robots;
    auto total = 0ms;
    for (const auto& [pair, approach] : result.assignments) {
        CHECK(missions.insert(pair.mission_id).second);
        CHECK(robots.insert(pair.robot_id).second);
        total += approach.time;
    }
    CHECK(total == 24s);
    std::ranges::reverse(data.snapshot.robots);
    std::ranges::reverse(data.snapshot.missions);
    std::ranges::reverse(data.estimates);
    CHECK(pairs(data.solve()) == pairs(result));
}

} // namespace
