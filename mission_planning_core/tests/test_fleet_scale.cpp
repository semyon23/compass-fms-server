#include "AssignmentCase.hpp"
#include "scenarios/DispatchBatch.hpp"

#include <algorithm>
#include <chrono>
#include <map>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

void check_winners(const DispatchBatch& batch, const AssignmentResult& result) {
    REQUIRE(result.status == AssignmentStatus::Complete);
    REQUIRE(result.source == batch.snapshot.id);
    REQUIRE(result.waiting.empty());
    REQUIRE(result.assignments.size() == batch.snapshot.missions.size());
    std::map<std::string, Assignment> winners;
    for (const auto& assignment : result.assignments)
        REQUIRE(winners.emplace(assignment.candidate.mission_id, assignment).second);
    for (std::size_t i = 0; i < batch.snapshot.missions.size(); ++i) {
        const auto& job = batch.snapshot.missions[i];
        const auto& winner = winners.at(job.mission_id);
        const auto& robot = i == 0 ? batch.snapshot.robots.back() : batch.snapshot.robots[i];
        const auto& step = job.requirements.steps.front();
        CHECK(winner.candidate == Candidate{job.mission_id, robot.robot_id, step.target_id, step.arrivals.front().node_id});
        CHECK(winner.approach.time == (i == 0 ? 3s : 2s));
        CHECK(winner.approach.empty_distance_m == (i == 0 ? 2 : 1));
    }
}

void check_refinement(int missions, int robots) {
    const DispatchBatch batch(missions, robots, robots);
    const MissionPlanner planner;
    const auto allowed = planner.prepare_candidates(batch.snapshot).value();
    REQUIRE(allowed.exclusions.empty());
    REQUIRE(allowed.candidates.size() == batch.bounds.size());
    REQUIRE(allowed.candidates.size() == static_cast<std::size_t>(missions * robots));
    check_winners(batch, planner.assign(batch.snapshot, batch.verified).value());

    auto estimates = batch.bounds;
    for (const auto count : {missions, 1}) {
        auto result = planner.assign(batch.snapshot, estimates).value();
        REQUIRE(result.estimates_needed.size() == static_cast<std::size_t>(count));
        batch.refine(estimates, result);
    }
    check_winners(batch, planner.assign(batch.snapshot, estimates).value());
}

TEST_CASE("A single mission selects the faster spare after R1 encounters traffic", "[scale]") {
    check_refinement(1, 100);
}

TEST_CASE("Twenty missions on thirty robots need only 21 refinements in the delayed approach case", "[scale]") {
    check_refinement(20, 30);
}

TEST_CASE("Fifty missions on one hundred robots give the same winners with 51 or 5000 verified routes", "[scale]") {
    check_refinement(50, 100);
}

TEST_CASE("One free robot serves just one of fifty waiting jobs on a hundred robot map", "[scale]") {
    const DispatchBatch batch(50, 100, 1);
    const MissionPlanner planner;
    const auto allowed = planner.prepare_candidates(batch.snapshot).value();
    REQUIRE(allowed.candidates.size() == 50);
    CHECK(allowed.exclusions.size() == 4950);
    auto estimates = batch.bounds;
    const auto request = planner.assign(batch.snapshot, estimates).value();
    REQUIRE(request.estimates_needed.size() == 1);
    batch.refine(estimates, request);
    const auto result = planner.assign(batch.snapshot, estimates).value();
    REQUIRE(result.status == AssignmentStatus::Complete);
    REQUIRE(pairs(result) == std::vector<std::string>{"M1/R1"});
    REQUIRE(result.waiting.size() == 49);
    for (const auto& entry : result.waiting) CHECK(entry.reason == WaitReason::RobotAssignedElsewhere);
}

TEST_CASE("Equal optimistic times can require all hundred refinements before distance breaks the tie", "[scale]") {
    AssignmentCase data(1, 100);
    for (int r = 1; r <= 100; ++r)
        data.route(1, r, 1s).value = ApproachLowerBound{1s};

    for (int round = 1; round <= 100; ++round) {
        const auto request = data.solve();
        REQUIRE(request.status == AssignmentStatus::NeedsEstimates);
        REQUIRE(request.estimate_request == EstimateRequest::WithTraffic);
        REQUIRE(request.assignments.empty());
        REQUIRE(request.estimates_needed.size() == 1);
        const auto it = std::ranges::find(data.estimates, request.estimates_needed.front(), &PairEstimate::candidate);
        REQUIRE(it != data.estimates.end());
        REQUIRE(std::holds_alternative<ApproachLowerBound>(it->value));
        const auto index = std::distance(data.estimates.begin(), it);
        it->value = ApproachCost{1s, static_cast<double>(100 - index)};
    }
    const auto result = data.solve();
    REQUIRE(result.status == AssignmentStatus::Complete);
    REQUIRE(pairs(result) == std::vector<std::string>{"M1/R100"});
    CHECK(result.assignments.front().approach.empty_distance_m == 1);
}

TEST_CASE("Permuting a fleet keeps critical, protected and addressed missions on the same robots", "[scale]") {
    AssignmentCase data(50, 100);
    for (std::size_t i = 3; i < data.snapshot.robots.size(); ++i)
        data.snapshot.robots[i].availability = Availability::Busy;
    data.mission(50).priority = MissionPriority::Critical;
    data.mission(49).confirmed_skips = 2;
    data.mission(48).priority = MissionPriority::High;
    data.mission(48).requested_robot_id = "R1";
    data.mission(47).priority = MissionPriority::Critical;
    data.mission(47).requested_robot_id = "R100";
    for (int m = 1; m <= 50; ++m)
        for (int r = 1; r <= 3; ++r)
            data.route(m, r, m < 47 ? 1s : 10s);

    for (int pass = 0; pass < 2; ++pass) {
        const auto result = data.solve();
        REQUIRE(result.status == AssignmentStatus::Complete);
        REQUIRE(pairs(result) == std::vector<std::string>{"M48/R1", "M49/R3", "M50/R2"});
        REQUIRE(result.waiting.size() == 47);
        const auto held = std::ranges::find(result.waiting, "M47", &WaitingMission::mission_id);
        REQUIRE(held != result.waiting.end());
        CHECK(held->reason == WaitReason::RequestedRobotUnavailable);
        std::ranges::reverse(data.snapshot.robots);
        std::ranges::reverse(data.snapshot.missions);
        std::ranges::reverse(data.estimates);
    }
}

TEST_CASE("A connected 5000-pair search resumes without publishing incomplete assignments", "[scale][budget]") {
    const DispatchBatch batch(50, 100, 100);
    const MissionPlanner planner;
    std::size_t checks = 0;
    PlanningOptions options;
    options.time_limit_reached = [&] { ++checks; return false; };
    check_winners(batch, planner.assign(batch.snapshot, batch.verified, options).value());

    // Делим работу по опросам срока, чтобы результат не зависел от загрузки машины.
    const auto limit = checks / 2;
    options.time_limit_reached = [&] { return ++checks >= limit; };
    AssignmentCheckpoint saved;
    for (int cycle = 1; cycle <= 8; ++cycle) {
        checks = 0;
        auto result = planner.assign(batch.snapshot, batch.verified, options, saved).value();
        if (result.status == AssignmentStatus::Complete) {
            REQUIRE(cycle > 1);
            REQUIRE_FALSE(result.checkpoint);
            check_winners(batch, result);
            return;
        }
        REQUIRE(result.status == AssignmentStatus::Partial);
        REQUIRE(result.assignments.empty());
        REQUIRE(result.waiting.size() == 50);
        REQUIRE(std::ranges::all_of(result.waiting, [](const auto& entry) {
            return entry.reason == WaitReason::TimeLimit;
        }));
        REQUIRE(result.checkpoint);
        saved = result.checkpoint;
    }
    FAIL("No progress while resuming a connected group");
}

} // namespace
