#include "AssignmentCase.hpp"

#include <algorithm>
#include <chrono>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

void apply_release(AssignmentCase& data, RobotSnapshot& robot) {
    auto& snapshot = data.snapshot;
    ++snapshot.id.sequence;
    robot.availability = Availability::Ready;
    const MissionPlanner planner;
    if (!data.estimates.empty())
        CHECK(planner.assign(snapshot, data.estimates) == std::unexpected(PlanningError::SnapshotMismatch));
    data.estimates.clear();
    const auto prepared = planner.prepare_candidates(snapshot).value();
    for (const auto& pair : prepared.candidates)
        data.estimates.push_back({snapshot.id, pair, ApproachCost{1s, 1}});
}

void confirm(AssignmentCase& data, const Candidate& chosen) {
    auto& snapshot = data.snapshot;
    const ConfirmedAssignments applied{snapshot.id, {chosen}};
    const auto review = MissionPlanner{}.review_confirmed(snapshot, data.estimates, applied).value();
    for (const auto& skip : review.skips) {
        REQUIRE(skip.mission_id != "M48");
        auto mission = std::ranges::find(snapshot.missions, skip.mission_id, &MissionRequest::mission_id);
        REQUIRE(mission != snapshot.missions.end());
        REQUIRE(skip.queued_at == mission->queued_at);
        mission->confirmed_skips = skip.confirmed_skips;
    }
    std::erase_if(snapshot.missions, [&](const auto& job) { return job.mission_id == chosen.mission_id; });
}

TEST_CASE("Incoming missions never take a robot already dispatched by an earlier event", "[scale][events]") {
    AssignmentCase data(0, 100);
    auto& snapshot = data.snapshot;
    for (int i = 1; i <= 50; ++i) {
        CAPTURE(i);
        ++snapshot.id.sequence;
        snapshot.missions = {job("M" + std::to_string(i))};
        data.estimates.clear();
        for (int r = 1; r <= 100; ++r)
            data.route(i, r, r * 1s);
        const auto result = data.solve();
        REQUIRE(result.source == snapshot.id);
        REQUIRE(result.status == AssignmentStatus::Complete);
        REQUIRE(result.assignments.size() == 1);
        const auto& choice = result.assignments.front().candidate;
        CHECK(choice.mission_id == snapshot.missions.front().mission_id);
        auto& next = snapshot.robots.at(i - 1);
        REQUIRE(choice.robot_id == next.robot_id);
        next.availability = Availability::Busy;
    }
}

TEST_CASE("Fifty queued missions are served one release at a time with confirmed skips", "[scale][events]") {
    AssignmentCase data(50, 100);
    auto& snapshot = data.snapshot;
    for (auto& robot : snapshot.robots) robot.availability = Availability::Busy;
    for (int i = 1; i <= 50; ++i) data.mission(i).queued_at = QueueTime{i * 1ms};
    snapshot.calculation_time = QueueTime{1s};
    data.mission(1).priority = MissionPriority::Low;
    data.mission(48).requested_robot_id = "R100";
    data.mission(49).priority = MissionPriority::High;
    data.mission(50).priority = MissionPriority::Critical;
    const auto initial = data.solve();
    REQUIRE(initial.assignments.empty());
    REQUIRE(initial.waiting.size() == 50);

    std::vector<int> expected_order{50, 49};
    for (int m = 1; m <= 48; ++m) expected_order.push_back(m);
    for (int turn = 1; turn <= 50; ++turn) {
        CAPTURE(turn);
        auto& robot = snapshot.robots.at(turn == 50 ? 99 : turn - 1);
        apply_release(data, robot);
        const auto result = data.solve();
        REQUIRE(result.status == AssignmentStatus::Complete);
        REQUIRE(result.assignments.size() == 1);
        CHECK(result.waiting.size() + 1 == snapshot.missions.size());
        const auto& chosen = result.assignments.front().candidate;
        REQUIRE(chosen.mission_id == "M" + std::to_string(expected_order.at(turn - 1)));
        REQUIRE(chosen.robot_id == robot.robot_id);

        confirm(data, chosen);
        if (turn == 2) REQUIRE(snapshot.missions.front().confirmed_skips == 2);
        robot.availability = Availability::Busy;
    }
    CHECK(snapshot.missions.empty());
}

TEST_CASE("Five robots compete for three jobs and exchange two approaches after refinement", "[events][walkthrough]") {
    AssignmentCase data(3, 5);
    auto& snapshot = data.snapshot;
    data.mission(1).priority = MissionPriority::Critical;
    data.mission(2).requested_robot_id = "R3";
    data.mission(3).priority = MissionPriority::High;
    for (int m : {1, 3}) data.mission(m).requirements.required_equipment = {"lift"};
    for (int r : {1, 2, 4}) snapshot.robots[r - 1].capabilities.equipment = {"lift"};
    snapshot.robots[3].availability = Availability::Busy;

    const MissionPlanner planner;
    const auto prepared = planner.prepare_candidates(snapshot).value();
    REQUIRE(prepared.candidates.size() == 5);
    const auto lower = [&](int mission, int robot, std::chrono::seconds time) {
        data.route(mission, robot, time).value = ApproachLowerBound{time};
    };
    lower(1, 1, 1s);
    lower(1, 2, 2s);
    lower(2, 3, 2s);
    lower(3, 1, 2s);
    lower(3, 2, 1s);
    const auto first = data.solve();
    REQUIRE(first.estimate_request == EstimateRequest::WithTraffic);
    REQUIRE(first.assignments.empty());
    REQUIRE(first.estimates_needed == std::vector<Candidate>{
        {"M1", "R1", "source", "A"}, {"M3", "R2", "source", "A"}, {"M2", "R3", "source", "A"}});

    const auto refine = [&](const Candidate& pair, ApproachCost cost) {
        const auto route = std::ranges::find(data.estimates, pair, &PairEstimate::candidate);
        REQUIRE(route != data.estimates.end());
        REQUIRE(std::holds_alternative<ApproachLowerBound>(route->value));
        route->value = cost;
    };
    for (const auto& pair : first.estimates_needed)
        refine(pair, {pair.robot_id == "R1" ? 10s : 2s, 1});
    const auto second = data.solve();
    REQUIRE(second.assignments.empty());
    REQUIRE(second.estimates_needed == std::vector<Candidate>{
        {"M1", "R2", "source", "A"}, {"M3", "R1", "source", "A"}});
    for (const auto& pair : second.estimates_needed) refine(pair, {3s, 2});

    const auto result = data.solve();
    REQUIRE(result.status == AssignmentStatus::Complete);
    REQUIRE(pairs(result) == std::vector<std::string>{"M1/R2", "M2/R3", "M3/R1"});
    ConfirmedAssignments applied{snapshot.id, {}};
    for (const auto& assignment : result.assignments) applied.assignments.push_back(assignment.candidate);
    const auto review = planner.review_confirmed(snapshot, data.estimates, applied).value();
    CHECK(review.skips.empty());
}

} // namespace
