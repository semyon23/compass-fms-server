#include "AssignmentCase.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <vector>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

struct Run {
    AssignmentResult result;
    std::vector<std::size_t> batch_sizes;
};

// Control сохраняет уточнения одного снимка и заменяет только запрошенные оценки.
Run refine(const AssignmentCase& full, std::vector<PairEstimate> estimates) {
    std::map<Candidate, std::size_t> index;
    REQUIRE(full.estimates.size() == estimates.size());
    for (std::size_t i = 0; i < estimates.size(); ++i)
        index.emplace(estimates[i].candidate, i);

    Run run;
    for (;;) {
        run.result = MissionPlanner{}.assign(full.snapshot, estimates).value();
        REQUIRE(run.result.source == full.snapshot.id);
        if (run.result.status == AssignmentStatus::Complete) return run;
        REQUIRE(run.result.status == AssignmentStatus::NeedsEstimates);
        REQUIRE(run.result.estimate_request == EstimateRequest::WithTraffic);
        REQUIRE(run.result.assignments.empty());
        REQUIRE_FALSE(run.result.estimates_needed.empty());

        std::set<std::string> jobs, robots;
        run.batch_sizes.push_back(run.result.estimates_needed.size());
        for (const auto& candidate : run.result.estimates_needed) {
            REQUIRE(jobs.insert(candidate.mission_id).second);
            REQUIRE(robots.insert(candidate.robot_id).second);
            const auto i = index.at(candidate);
            REQUIRE(full.estimates[i].candidate == candidate);
            REQUIRE(std::holds_alternative<ApproachLowerBound>(estimates[i].value));
            estimates[i] = full.estimates[i];
        }
    }
}

void compare_with_full(const AssignmentResult& actual, const AssignmentResult& expected) {
    REQUIRE(expected.status == AssignmentStatus::Complete);
    REQUIRE(actual.status == AssignmentStatus::Complete);
    REQUIRE(actual.estimates_needed.empty());
    REQUIRE(actual.assignments.size() == expected.assignments.size());
    REQUIRE(actual.waiting.size() == expected.waiting.size());
    for (std::size_t i = 0; i < expected.assignments.size(); ++i) {
        const auto& a = actual.assignments[i];
        const auto& b = expected.assignments[i];
        REQUIRE(a.candidate == b.candidate);
        REQUIRE(a.approach.time == b.approach.time);
        REQUIRE(a.approach.empty_distance_m == b.approach.empty_distance_m);
    }
    for (std::size_t i = 0; i < expected.waiting.size(); ++i)
        REQUIRE(actual.waiting[i].mission_id == expected.waiting[i].mission_id);
}

TEST_CASE("Selective refinement agrees with the full matrix on every three-by-three availability graph",
          "[estimation][reference]") {
    AssignmentCase full(3, 3);
    SECTION("same priority and ties") {}
    SECTION("critical, protected and ordinary work") {
        full.mission(2).priority = MissionPriority::Critical;
        full.mission(3).confirmed_skips = 2;
    }
    for (int mask = 0; mask < 512; ++mask) {
        CAPTURE(mask);
        full.estimates.clear();
        std::vector<PairEstimate> bounds;
        for (int m = 1; m <= 3; ++m) {
            for (int r = 1; r <= 3; ++r) {
                const auto bit = (m - 1) * 3 + r - 1;
                const auto lower = ((m + r) % 3) * 1s;
                const auto delay = ((m * r + mask) % 4) * 1s;
                auto& route = full.route(m, r, lower + delay, (m + 2 * r) % 4);
                if (!(mask & (1 << bit)))
                    route.value = bit % 2 ? EstimateIssue::NoPathInWindow : EstimateIssue::TemporarilyBlocked;
                bounds.push_back({full.snapshot.id, route.candidate, ApproachLowerBound{lower}});
            }
        }
        const auto run = refine(full, std::move(bounds));
        compare_with_full(run.result, full.solve());
    }
}

TEST_CASE("An addressed job and a shared destination allow different speeds and competing arrivals",
          "[estimation][reference]") {
    AssignmentCase full(2, 3);
    full.mission(2).requested_robot_id = "R1";
    for (auto& job : full.snapshot.missions)
        job.requirements.steps.front().arrivals = {{"A", {}}, {"B", {}}};

    std::vector<PairEstimate> bounds;
    for (int m = 1; m <= 2; ++m) {
        for (int r = 1; r <= (m == 2 ? 1 : 3); ++r) {
            for (const auto& node : {"A", "B"}) {
                const int meters = (r == 3 ? 12 : 6) + (node[0] == 'B' ? 2 : 0);
                const int speed = r == 3 ? 2 : 1;
                const auto travel = 1s * meters / speed;
                const auto wait = r == 2 || node[0] == 'A' ? 10s : 0s;
                auto& route = full.route(m, r, travel + wait, meters, node);
                bounds.push_back({full.snapshot.id, route.candidate, ApproachLowerBound{travel}});
            }
        }
    }
    const auto run = refine(full, std::move(bounds));
    compare_with_full(run.result, full.solve());
    REQUIRE(pairs(run.result) == std::vector<std::string>{"M1/R3", "M2/R1"});
    CHECK(run.result.assignments[0].candidate.arrival_node_id == "B");
}

TEST_CASE("Equal optimistic times may require every route before the winner is known", "[estimation][reference]") {
    AssignmentCase full(1, 3);
    std::vector<PairEstimate> bounds;
    for (int r = 1; r <= 3; ++r) {
        const auto& route = full.route(1, r, 2s, 4 - r);
        bounds.push_back({full.snapshot.id, route.candidate, ApproachLowerBound{2s}});
    }
    const auto run = refine(full, std::move(bounds));
    CHECK(run.batch_sizes == std::vector<std::size_t>{1, 1, 1});
    CHECK(pairs(run.result) == std::vector<std::string>{"M1/R3"});
    compare_with_full(run.result, full.solve());
}

TEST_CASE("A delayed first approach needs just one extra route in the synthetic group",
          "[estimation][reference][group]") {
    int jobs = 20;
    int robots = 30;
    SECTION("twenty jobs on thirty robots") {}
    SECTION("fifty jobs on one hundred robots") { jobs = 50; robots = 100; }
    AssignmentCase full(jobs, robots);
    std::vector<PairEstimate> bounds;
    for (int m = 1; m <= jobs; ++m) {
        for (int r = 1; r <= robots; ++r) {
            const bool alternate = m == 1 && r == jobs + 1;
            const auto lower = m == r ? 1s : (alternate ? 2s : 90s);
            const auto delay = m == 1 && r == 1 ? 9s : 1s;
            auto& route = full.route(m, r, lower + delay, lower.count());
            bounds.push_back({full.snapshot.id, route.candidate, ApproachLowerBound{lower}});
        }
    }
    const auto run = refine(full, std::move(bounds));
    CHECK(run.batch_sizes == std::vector<std::size_t>{static_cast<std::size_t>(jobs), 1});
    REQUIRE(run.result.assignments.size() == static_cast<std::size_t>(jobs));
    CHECK(run.result.assignments.front().candidate.robot_id == "R" + std::to_string(jobs + 1));
    compare_with_full(run.result, full.solve());
}

TEST_CASE("Independent components agree with a single flow on all three by three graphs",
          "[budget][reference]") {
    AssignmentCase joined(3, 3);
    joined.mission(1).priority = MissionPriority::Critical;
    joined.mission(3).confirmed_skips = 2;
    auto split = joined;
    for (auto& mission : split.snapshot.missions) {
        auto& step = mission.requirements.steps.front();
        step.target_id = "station-" + mission.mission_id;
        step.arrivals.front().node_id = "node-" + mission.mission_id;
    }

    std::size_t nonempty_partial = 0;
    for (int mask = 0; mask < 512; ++mask) {
        CAPTURE(mask);
        joined.estimates.clear();
        split.estimates.clear();
        for (int m = 1; m <= 3; ++m) {
            for (int r = 1; r <= 3; ++r) {
                const int bit = 3 * (m - 1) + r - 1;
                auto& route = joined.route(m, r, (1 + (m + r) % 3) * 1s, (r * m) % 3);
                if (!(mask & (1 << bit))) route.value = EstimateIssue::NoPathInWindow;
                const auto& step = split.mission(m).requirements.steps.front();
                auto& separate = split.route(m, r, 0ms, 0, step.arrivals.front().node_id);
                separate.candidate.target_id = step.target_id;
                separate.value = route.value;
            }
        }
        // Одна общая цель заставляет решать задачу единым потоком с теми же ценами.
        const auto reference = joined.solve();
        const auto complete = split.solve();
        REQUIRE(pairs(complete) == pairs(reference));
        REQUIRE(complete.waiting.size() == reference.waiting.size());
        for (std::size_t i = 0; i < reference.waiting.size(); ++i) {
            CHECK(complete.waiting[i].mission_id == reference.waiting[i].mission_id);
            CHECK(complete.waiting[i].reason == reference.waiting[i].reason);
        }

        for (auto& route : split.estimates) {
            if (!std::holds_alternative<ApproachCost>(route.value)) continue;
            const auto original = route.value;
            route.value = ApproachLowerBound{0ms};
            const auto result = split.solve().finish_at_time_limit();
            route.value = original;
            if (result.status == AssignmentStatus::Partial && !result.assignments.empty())
                ++nonempty_partial;
            REQUIRE(result.estimates_needed.empty());
            for (const auto& assigned : result.assignments) {
                const auto it = std::ranges::find(complete.assignments, assigned.candidate, &Assignment::candidate);
                REQUIRE(it != complete.assignments.end());
                CHECK(it->approach.time == assigned.approach.time);
                CHECK(it->approach.empty_distance_m == assigned.approach.empty_distance_m);
            }
        }
    }
    CHECK(nonempty_partial > 0);
}

} // namespace
