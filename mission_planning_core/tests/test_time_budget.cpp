#include "AssignmentCase.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

// Ровно одна проверка срока возвращает true. После неё ядро должно выйти из поиска.
struct BudgetProbe {
    std::size_t checks{};
    std::size_t stop_at{};

    PlanningOptions options() {
        PlanningOptions result;
        result.time_limit_reached = [this] { return ++checks == stop_at; };
        return result;
    }
};

void expect_partial(const AssignmentResult& result, const AssignmentSnapshot& snapshot) {
    REQUIRE(result.status == AssignmentStatus::Partial);
    CHECK(result.source == snapshot.id);
    CHECK(result.estimate_request == EstimateRequest::None);
    CHECK(result.estimates_needed.empty());
    CHECK_FALSE(result.on_time_limit.has_value());
    CHECK(result.waiting.size() + result.assignments.size() == snapshot.missions.size());
    CHECK(std::ranges::is_sorted(result.waiting, {}, &WaitingMission::mission_id));
}

void expect_wait(const AssignmentResult& result, const std::string& mission, WaitReason reason) {
    const auto item = std::ranges::find(result.waiting, mission, &WaitingMission::mission_id);
    REQUIRE(item != result.waiting.end());
    CHECK(item->reason == reason);
}

AssignmentCase separate_destinations(int missions, int robots) {
    AssignmentCase data(missions, robots);
    for (auto& mission : data.snapshot.missions) {
        auto& step = mission.requirements.steps.front();
        step.target_id = "station-" + mission.mission_id;
        step.arrivals.front().node_id = "node-" + mission.mission_id;
    }
    return data;
}

PairEstimate& approach(AssignmentCase& data, int mission, int robot) {
    const auto& step = data.mission(mission).requirements.steps.front();
    auto& route = data.route(mission, robot, 1s, 2, step.arrivals.front().node_id);
    route.candidate.target_id = step.target_id;
    return route;
}

TEST_CASE("A cancelled preparation never exposes an incomplete candidate set", "[budget]") {
    AssignmentCase data(3, 70);
    const MissionPlanner planner;
    BudgetProbe full;
    const auto prepared = planner.prepare_candidates(data.snapshot, full.options()).value();
    REQUIRE(prepared.candidates.size() == 210);
    REQUIRE(full.checks > data.snapshot.missions.size());
    for (std::size_t stop = 1; stop <= full.checks; ++stop) {
        BudgetProbe probe{0, stop};
        CHECK(planner.prepare_candidates(data.snapshot, probe.options()) == std::unexpected(PlanningError::TimeLimit));
        CHECK(probe.checks == stop);
    }
}

TEST_CASE("Control shares one deadline across preparation, estimation and repeated selection", "[budget]") {
    AssignmentCase data(1, 1);
    data.route(1, 1, 0ms).value = ApproachLowerBound{1s};
    auto elapsed = 0ms;
    PlanningOptions options;
    options.time_limit_reached = [&] { return elapsed >= 50ms; };
    REQUIRE(MissionPlanner{}.prepare_candidates(data.snapshot, options)->candidates.size() == 1);
    elapsed += 32ms;
    const auto request = data.solve(options);
    REQUIRE(request.status == AssignmentStatus::NeedsEstimates);
    elapsed += 18ms;
    data.estimates[0].value = ApproachCost{4s, 3};
    const auto late = data.solve(options);
    expect_partial(late, data.snapshot);
    CHECK(late.assignments.empty());
    expect_wait(late, "M1", WaitReason::TimeLimit);

    elapsed = 0ms;
    const auto resumed = data.solve(options);
    CHECK(resumed.status == AssignmentStatus::Complete);
    CHECK(pairs(resumed) == std::vector<std::string>{"M1/R1"});
}

TEST_CASE("At every cutoff a connected flow is discarded until the last reassignment is known", "[budget]") {
    AssignmentCase data(2, 2);
    data.route(1, 1, 1s);
    data.route(1, 2, 2s);
    data.route(2, 1, 1s);
    data.route(2, 2, 30s);
    BudgetProbe full;
    CHECK(pairs(data.solve(full.options())) == std::vector<std::string>{"M1/R2", "M2/R1"});
    for (std::size_t stop = 1; stop <= full.checks; ++stop) {
        CAPTURE(stop);
        BudgetProbe probe{0, stop};
        const auto result = data.solve(probe.options());
        expect_partial(result, data.snapshot);
        CHECK(probe.checks == stop);
        CHECK(result.assignments.empty());
        expect_wait(result, "M1", WaitReason::TimeLimit);
        expect_wait(result, "M2", WaitReason::TimeLimit);
    }
}

TEST_CASE("An interruption keeps an earlier independent group and its actual competition reasons", "[budget]") {
    auto data = separate_destinations(4, 3);
    data.mission(4).priority = MissionPriority::Critical;
    data.mission(4).requested_robot_id = "R3";
    data.mission(3).requested_robot_id = "R3";
    data.snapshot.pair_constraints = {{"M1", "R3", "outside"}, {"M2", "R3", "outside"}};
    for (int m : {1, 2})
        for (int r : {1, 2}) approach(data, m, r);
    approach(data, 3, 3);
    approach(data, 4, 3);
    BudgetProbe full;
    CHECK(pairs(data.solve(full.options())) == std::vector<std::string>{"M1/R1", "M2/R2", "M4/R3"});
    bool saw_independent = false;
    for (std::size_t stop = 1; stop <= full.checks; ++stop) {
        BudgetProbe probe{0, stop};
        const auto result = data.solve(probe.options());
        expect_partial(result, data.snapshot);
        if (result.assignments.empty()) continue;
        saw_independent = true;
        REQUIRE(pairs(result) == std::vector<std::string>{"M4/R3"});
        expect_wait(result, "M1", WaitReason::TimeLimit);
        expect_wait(result, "M2", WaitReason::TimeLimit);
        expect_wait(result, "M3", WaitReason::HigherPriority);
    }
    CHECK(saw_independent);
}

TEST_CASE("A pending senior job holds its robot while unrelated work survives an external timeout", "[budget]") {
    auto data = separate_destinations(3, 2);
    data.mission(1).requested_robot_id = "R1";
    data.mission(2).requested_robot_id = "R1";
    data.mission(3).requested_robot_id = "R2";
    data.mission(1).priority = MissionPriority::Critical;
    data.mission(2).confirmed_skips = 2;
    approach(data, 2, 1);
    approach(data, 3, 2);
    SECTION("initial estimate absent") {}
    SECTION("unknown") { approach(data, 1, 1).value = EstimateIssue::Unknown; }
    SECTION("incomplete search") { approach(data, 1, 1).value = EstimateIssue::SearchLimit; }
    SECTION("traffic refinement pending") { approach(data, 1, 1).value = ApproachLowerBound{20s}; }
    SECTION("protected versus high") {
        data.mission(1).priority = MissionPriority::Low;
        data.mission(1).confirmed_skips = 2;
        data.mission(2).priority = MissionPriority::High;
        data.mission(2).confirmed_skips = 0;
        approach(data, 1, 1).value = ApproachLowerBound{20s};
    }
    auto request = data.solve();
    REQUIRE(request.status == AssignmentStatus::NeedsEstimates);
    CHECK(request.assignments.empty());
    REQUIRE(request.estimates_needed.size() == 1);
    CHECK(request.estimates_needed[0].mission_id == "M1");
    const auto partial = std::move(request).finish_at_time_limit();
    expect_partial(partial, data.snapshot);
    REQUIRE(pairs(partial) == std::vector<std::string>{"M3/R2"});
    expect_wait(partial, "M1", WaitReason::TimeLimit);
    expect_wait(partial, "M2", WaitReason::TimeLimit);
    const ConfirmedAssignments applied{partial.source, {partial.assignments.front().candidate}};
    CHECK(MissionPlanner{}.review_confirmed(data.snapshot, data.estimates, applied).value().skips.empty());
}

TEST_CASE("An indirect chain through alternative robots cannot be split at the deadline", "[budget]") {
    auto data = separate_destinations(4, 4);
    data.mission(1).priority = MissionPriority::Critical;
    data.mission(1).requested_robot_id = "R1";
    data.mission(4).requested_robot_id = "R4";
    data.snapshot.pair_constraints = {{"M2", "R3", "x"}, {"M2", "R4", "x"},
                                      {"M3", "R1", "x"}, {"M3", "R4", "x"}};
    approach(data, 2, 1);
    approach(data, 2, 2);
    approach(data, 3, 2);
    approach(data, 3, 3);
    approach(data, 4, 4);
    SECTION("missing route") {}
    SECTION("reversible preliminary choice") { approach(data, 1, 1).value = ApproachLowerBound{2s}; }
    SECTION("reordered input") {
        std::ranges::reverse(data.snapshot.missions);
        std::ranges::reverse(data.snapshot.robots);
        std::ranges::reverse(data.estimates);
    }
    const auto partial = data.solve().finish_at_time_limit();
    expect_partial(partial, data.snapshot);
    CHECK(pairs(partial) == std::vector<std::string>{"M4/R4"});
}

TEST_CASE("Shared stations and physical arrivals link otherwise disjoint jobs", "[budget]") {
    auto data = separate_destinations(2, 2);
    data.mission(1).requested_robot_id = "R1";
    data.mission(2).requested_robot_id = "R2";
    auto& steps = data.mission(2).requirements.steps;
    SECTION("same station with different arrivals") { steps[0].target_id = "station-M1"; }
    SECTION("same arrival with different station IDs") { steps[0].arrivals[0].node_id = "node-M1"; }
    SECTION("later drop-off at the same physical node") {
        steps.push_back({"end", {{"node-M1", {}}}, {}, {}});
    }
    SECTION("alternative arrival") {
        data.mission(1).requirements.steps[0].arrivals.push_back({"node-M2", {}});
    }
    approach(data, 2, 2);
    const auto result = data.solve().finish_at_time_limit();
    expect_partial(result, data.snapshot);
    CHECK(result.assignments.empty());
}

TEST_CASE("Definitive exclusions preserve their waiting reasons and do not claim a robot", "[budget]") {
    auto data = separate_destinations(5, 2);
    data.mission(1).requested_robot_id = "R1";
    data.mission(2).requested_robot_id = "R2";
    data.mission(3).requested_robot_id = "R1";
    data.mission(4).requested_robot_id = "R1";
    data.mission(5).requested_robot_id = "gone";
    approach(data, 1, 1);
    approach(data, 3, 1).value = EstimateIssue::NoPathInWindow;
    approach(data, 4, 1).value = EstimateIssue::TemporarilyBlocked;
    const auto result = data.solve().finish_at_time_limit();
    expect_partial(result, data.snapshot);
    CHECK(pairs(result) == std::vector<std::string>{"M1/R1"});
    expect_wait(result, "M2", WaitReason::TimeLimit);
    expect_wait(result, "M3", WaitReason::NoPathInWindow);
    expect_wait(result, "M4", WaitReason::TemporarilyBlocked);
    expect_wait(result, "M5", WaitReason::RequestedRobotUnavailable);
}

TEST_CASE("Resume reuses verified approaches only while the snapshot is current", "[budget]") {
    auto data = separate_destinations(2, 2);
    data.mission(1).requested_robot_id = "R1";
    data.mission(2).requested_robot_id = "R2";
    approach(data, 1, 1).value = ApproachLowerBound{1s};
    approach(data, 2, 2).value = ApproachLowerBound{2s};
    auto first = data.solve();
    REQUIRE(first.estimates_needed.size() == 2);
    data.estimates[0].value = ApproachCost{5s, 3};
    auto next = data.solve();
    CHECK(next.estimates_needed == std::vector<Candidate>{data.estimates[1].candidate});
    const auto partial = std::move(next).finish_at_time_limit();
    REQUIRE(pairs(partial) == std::vector<std::string>{"M1/R1"});

    ++data.snapshot.id.sequence;
    data.snapshot.robots[0].availability = Availability::Busy;
    const MissionPlanner planner;
    CHECK(planner.assign(data.snapshot, data.estimates) == std::unexpected(PlanningError::SnapshotMismatch));
    CHECK(planner.review_confirmed(data.snapshot, {}, {partial.source, {partial.assignments[0].candidate}}) ==
          std::unexpected(PlanningError::SnapshotMismatch));
    data.estimates.clear();
    const auto refreshed = data.solve();
    REQUIRE(refreshed.estimates_needed.size() == 1);
    CHECK(refreshed.estimates_needed[0].mission_id == "M2");
    approach(data, 2, 2);
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M2/R2"});
}

TEST_CASE("Every interruption while requesting estimates stops further queries", "[budget]") {
    auto data = separate_destinations(2, 2);
    data.mission(1).requested_robot_id = "R1";
    data.mission(2).requested_robot_id = "R2";
    approach(data, 1, 1);
    SECTION("missing initial estimate") {}
    SECTION("optimistic traffic estimate") { approach(data, 2, 2).value = ApproachLowerBound{1s}; }
    BudgetProbe full;
    const auto request = data.solve(full.options());
    REQUIRE(request.status == AssignmentStatus::NeedsEstimates);
    bool kept_verified = false;
    for (std::size_t stop = 1; stop <= full.checks; ++stop) {
        BudgetProbe probe{0, stop};
        const auto result = data.solve(probe.options());
        expect_partial(result, data.snapshot);
        REQUIRE(probe.checks == stop);
        expect_wait(result, "M2", WaitReason::TimeLimit);
        if (!result.assignments.empty()) {
            CHECK(pairs(result) == std::vector<std::string>{"M1/R1"});
            kept_verified = true;
        }
    }
    CHECK(kept_verified);
}

TEST_CASE("An unselected lower bound cannot delay a verified independent winner", "[budget]") {
    auto data = separate_destinations(2, 3);
    data.snapshot.pair_constraints = {{"M1", "R3", "x"}};
    data.mission(2).requested_robot_id = "R3";
    approach(data, 1, 1);
    approach(data, 1, 2).value = ApproachLowerBound{5s};
    approach(data, 2, 3).value = ApproachLowerBound{1s};
    auto request = data.solve();
    CHECK(request.estimates_needed == std::vector<Candidate>{data.estimates[2].candidate});
    CHECK(pairs(std::move(request).finish_at_time_limit()) == std::vector<std::string>{"M1/R1"});
    data.estimates[2].value = ApproachCost{4s, 2};
    const auto finished = data.solve().finish_at_time_limit();
    CHECK(finished.status == AssignmentStatus::Complete);
    CHECK(pairs(finished) == std::vector<std::string>{"M1/R1", "M2/R3"});
}

TEST_CASE("Newly missing data cannot turn a verified arrival into a completed job", "[budget]") {
    auto data = separate_destinations(1, 1);
    data.mission(1).requirements.steps.front().arrivals.push_back({"other", {}});
    approach(data, 1, 1);
    const auto result = data.solve().finish_at_time_limit();
    expect_partial(result, data.snapshot);
    CHECK(result.assignments.empty());
    expect_wait(result, "M1", WaitReason::TimeLimit);
}

TEST_CASE("A partial result counts skips only for confirmed assignments in a completed group", "[budget]") {
    auto data = separate_destinations(3, 2);
    data.mission(1).requested_robot_id = "R1";
    data.mission(2).requested_robot_id = "R1";
    data.mission(3).requested_robot_id = "R2";
    data.mission(1).priority = MissionPriority::Critical;
    data.mission(2).confirmed_skips = 1;
    approach(data, 1, 1);
    approach(data, 2, 1);
    const auto result = data.solve().finish_at_time_limit();
    REQUIRE(pairs(result) == std::vector<std::string>{"M1/R1"});
    expect_wait(result, "M2", WaitReason::HigherPriority);
    expect_wait(result, "M3", WaitReason::TimeLimit);
    const MissionPlanner planner;
    const ConfirmedAssignments none{result.source, {}};
    CHECK(planner.review_confirmed(data.snapshot, data.estimates, none).value().skips.empty());
    const ConfirmedAssignments applied{result.source, {result.assignments.front().candidate}};
    const auto review = planner.review_confirmed(data.snapshot, data.estimates, applied).value();
    CHECK(review.skips == std::vector<SkipUpdate>{{"M2", {}, 2}});
    CHECK(data.mission(2).confirmed_skips == 1);
}

AssignmentCase competing_jobs(int count) {
    AssignmentCase data(count, count);
    for (int m = 1; m <= count; ++m)
        for (int r = 1; r <= count; ++r)
            data.route(m, r, r == m ? 1s : 10s);
    return data;
}

AssignmentResult resume(const AssignmentCase& data, const AssignmentCheckpoint& saved,
                        const PlanningOptions& options = {}) {
    return MissionPlanner{}.assign(data.snapshot, data.estimates, options, saved).value();
}

TEST_CASE("A search larger than one cycle completes in bounded slices without publishing a trial flow", "[budget]") {
    const auto data = competing_jobs(8);
    BudgetProbe full;
    const auto expected = data.solve(full.options());
    const auto slice = full.checks / 2;
    REQUIRE(slice > 0);
    AssignmentCheckpoint saved;
    for (int cycle = 1; cycle <= 6; ++cycle) {
        BudgetProbe probe{0, slice};
        const auto result = resume(data, saved, probe.options());
        REQUIRE(probe.checks <= slice);
        if (result.status == AssignmentStatus::Complete) {
            REQUIRE(cycle > 1);
            CHECK_FALSE(result.checkpoint);
            CHECK(pairs(result) == pairs(expected));
            return;
        }
        expect_partial(result, data.snapshot);
        REQUIRE(result.assignments.empty());
        REQUIRE(result.checkpoint);
        saved = result.checkpoint;
    }
    FAIL("No progress across cycles");
}

TEST_CASE("Each saved network resumes to the same optimum even after reversing an earlier path", "[budget]") {
    AssignmentCase data(2, 2);
    data.route(1, 1, 1s);
    data.route(1, 2, 2s);
    data.route(2, 1, 1s);
    data.route(2, 2, 30s);
    BudgetProbe full;
    const auto expected = data.solve(full.options());
    REQUIRE(pairs(expected) == std::vector<std::string>{"M1/R2", "M2/R1"});
    std::size_t checkpoints = 0;
    for (std::size_t stop = 1; stop <= full.checks; ++stop) {
        BudgetProbe probe{0, stop};
        const auto saved = data.solve(probe.options()).checkpoint;
        if (!saved) continue;
        ++checkpoints;
        const auto result = resume(data, saved);
        REQUIRE(result.status == AssignmentStatus::Complete);
        CHECK(pairs(result) == pairs(expected));
    }
    CHECK(checkpoints > 0);
}

TEST_CASE("Resumption rechecks costs, ranks, admissibility and source before using saved flow", "[budget]") {
    auto data = competing_jobs(2);
    BudgetProbe full;
    const auto expected = data.solve(full.options());
    BudgetProbe last{0, full.checks};
    const auto saved = data.solve(last.options()).checkpoint;
    REQUIRE(saved);
    SECTION("same snapshot and different costs") {
        data.estimates[0].value = ApproachCost{50s, 2};
        CHECK(pairs(resume(data, saved)) == std::vector<std::string>{"M1/R2", "M2/R1"});
    }
    SECTION("a new optimistic estimate requires traffic verification") {
        data.estimates[0].value = ApproachLowerBound{1s};
        const auto result = resume(data, saved);
        CHECK(result.status == AssignmentStatus::NeedsEstimates);
        CHECK(result.estimates_needed == std::vector<Candidate>{data.estimates[0].candidate});
    }
    SECTION("robot no longer eligible") {
        data.snapshot.robots[0].availability = Availability::Busy;
        CHECK(pairs(resume(data, saved)) == std::vector<std::string>{"M2/R2"});
    }
    SECTION("same graph on a new snapshot starts a fresh search") {
        ++data.snapshot.id.sequence;
        for (auto& estimate : data.estimates) estimate.source = data.snapshot.id;
        BudgetProbe fresh;
        const auto result = resume(data, saved, fresh.options());
        CHECK(result.source == data.snapshot.id);
        CHECK(fresh.checks == full.checks);
        CHECK(pairs(result) == pairs(expected));
    }
    SECTION("reusing the same immutable checkpoint twice") {
        std::ranges::reverse(data.estimates);
        BudgetProbe first, second;
        CHECK(pairs(resume(data, saved, first.options())) == pairs(expected));
        CHECK(pairs(resume(data, saved, second.options())) == pairs(expected));
        CHECK(first.checks == second.checks);
        CHECK(first.checks < full.checks);
    }
}

TEST_CASE("Changing protection invalidates a checkpoint even when the candidate set is identical", "[budget]") {
    AssignmentCase data(2, 1);
    data.mission(2).confirmed_skips = 1;
    data.route(1, 1, 1s);
    data.route(2, 1, 3s);
    BudgetProbe full;
    REQUIRE(pairs(data.solve(full.options())) == std::vector<std::string>{"M1/R1"});
    BudgetProbe last{0, full.checks};
    const auto saved = data.solve(last.options()).checkpoint;
    REQUIRE(saved);
    PlanningOptions options;
    options.protection_after_skips = 1;
    CHECK(pairs(resume(data, saved, options)) == std::vector<std::string>{"M2/R1"});
}

} // namespace
