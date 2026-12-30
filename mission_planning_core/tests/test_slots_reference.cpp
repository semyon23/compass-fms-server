#include "SlotCase.hpp"

#include <array>
#include <optional>
#include <set>
#include <compare>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

// Независимый эталон. Ноль оставляет робота в очереди, остальные значения задают место.
using Choice = std::array<int, 3>;

struct Score {
    int missed_senior{};
    int waiting{};
    std::chrono::milliseconds time{};
    double distance{};
    std::array<bool, 3> skipped{};
    Choice places{};

    auto operator<=>(const Score&) const = default;
};

std::optional<Score> score(const SlotCase& data, const Choice& choice, const Choice& order) {
    std::set<int> used;
    Score result;
    for (int i = 0; i < 3; ++i) {
        const auto robot = order[i];
        const auto slot = choice[robot];
        if (slot == 0) {
            if (data.snapshot.requests[robot].charging_rank == 0) ++result.missed_senior;
            ++result.waiting;
            result.skipped[i] = true;
            continue;
        }
        if (!used.insert(slot).second) return {};
        const auto& route = data.estimates.at(robot * 3 + slot - 1);
        const auto* cost = std::get_if<ApproachCost>(&route.value);
        if (!cost) return {};
        result.time += cost->time;
        result.distance += cost->empty_distance_m;
        result.places[i] = slot;
    }
    return result;
}

Choice exhaustive(const SlotCase& data, const Choice& order) {
    Choice best{};
    std::optional<Score> minimum;
    for (int a = 0; a <= 3; ++a)
        for (int b = 0; b <= 3; ++b)
            for (int c = 0; c <= 3; ++c) {
                const Choice choice{a, b, c};
                const auto current = score(data, choice, order);
                if (current && (!minimum || *current < *minimum)) {
                    minimum = current;
                    best = choice;
                }
            }
    return best;
}

TEST_CASE("Slot allocation matches exhaustive search on every three robot, three place graph",
          "[slots][reference]") {
    MissionType type = MissionType::Parking;
    Choice order{0, 1, 2};
    SECTION("parking with equal ranks") {}
    SECTION("charger priority for R2") {
        type = MissionType::Charging;
        order = {1, 0, 2};
    }
    SlotCase data(3, 3, type);
    if (type == MissionType::Charging) {
        data.request(1).charging_rank = 1;
        data.request(3).charging_rank = 1;
    }
    for (int mask = 0; mask < 512; ++mask) {
        CAPTURE(mask);
        data.estimates.clear();
        for (int r = 1; r <= 3; ++r) {
            for (int s = 1; s <= 3; ++s) {
                const auto bit = (r - 1) * 3 + (s - 1);
                auto& route = data.route(r, s, ((r + 2 * s + mask) % 4) * 1s, (r * s + mask) % 3);
                if (!(mask & (1 << bit))) route.value = EstimateIssue::NoPathInWindow;
            }
        }
        const auto best = exhaustive(data, order);
        std::vector<Candidate> expected;
        for (int r = 0; r < 3; ++r)
            if (best[r]) expected.push_back(data.candidate(r + 1, best[r]));
        const auto result = data.solve();
        REQUIRE(result.status == AssignmentStatus::Complete);
        REQUIRE(allocations(result) == expected);
        REQUIRE(result.waiting.size() + expected.size() == 3);
    }
}

TEST_CASE("All resumable slot searches reproduce the optimum including reverse paths", "[slots][budget]") {
    SlotCase data(2, 2);
    data.route(1, 1, 1s);
    data.route(1, 2, 2s);
    data.route(2, 1, 1s);
    data.route(2, 2, 30s);
    const std::vector expected{data.candidate(1, 2), data.candidate(2, 1)};
    std::size_t checks = 0;
    PlanningOptions options;
    options.time_limit_reached = [&] { ++checks; return false; };
    REQUIRE(allocations(data.solve(options)) == expected);
    bool resumed = false;
    for (std::size_t stop = 1; stop <= checks; ++stop) {
        std::size_t step = 0;
        options.time_limit_reached = [&] { return ++step >= stop; };
        const auto partial = data.solve(options);
        REQUIRE(partial.status == AssignmentStatus::Partial);
        REQUIRE(partial.assignments.empty());
        REQUIRE(partial.estimates_needed.empty());
        REQUIRE(partial.waiting.size() == 2);
        if (partial.checkpoint) {
            resumed = true;
            CHECK(allocations(data.solve({}, partial.checkpoint)) == expected);
        }
    }
    REQUIRE(resumed);
}

TEST_CASE("A changed reservation or clearance excludes a previously selected slot on resumption", "[slots][budget]") {
    SlotCase data(1, 2, MissionType::Charging);
    data.route(1, 1, 1s);
    data.route(1, 2, 9s);
    PlanningOptions options;
    std::size_t checks = 0;
    options.time_limit_reached = [&] { ++checks; return false; };
    REQUIRE(allocations(data.solve(options)) == std::vector{data.candidate(1, 1)});
    options.time_limit_reached = [&] { return --checks == 0; };
    const auto saved = data.solve(options).checkpoint;
    REQUIRE(saved);
    SECTION("the slot has been reserved") { data.slot(1).state = SlotState::Reserved; }
    SECTION("exit clearance was withdrawn") { data.request(1).permitted.erase(data.request(1).permitted.begin()); }
    SECTION("snapshot has advanced") {
        ++data.snapshot.id.sequence;
        data.expect_error(PlanningError::SnapshotMismatch);
        data.slot(1).state = SlotState::Occupied;
        for (auto& estimate : data.estimates) estimate.source = data.snapshot.id;
    }
    const auto result = data.solve({}, saved);
    CHECK(result.source == data.snapshot.id);
    CHECK(allocations(result) == std::vector{data.candidate(1, 2)});
}

} // namespace
