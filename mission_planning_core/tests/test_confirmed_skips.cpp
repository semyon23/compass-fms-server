#include "Fleet.hpp"

#include <algorithm>
#include <limits>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

Candidate pair_for(std::string mission, std::string robot) {
    return {std::move(mission), std::move(robot), "source", "A"};
}

struct Distribution {
    AssignmentSnapshot snapshot{{"warehouse", 3, 10}, QueueTime{30s},
                                {ready("R1"), ready("R2")}, {job("M1"), job("M2"), job("M3")}, {}};
    ConfirmedAssignments confirmed{snapshot.id, {pair_for("M2", "R1"), pair_for("M3", "R2")}};
    std::vector<PairEstimate> estimates;

    Distribution() {
        snapshot.missions.front().queued_at = QueueTime{5s};
        snapshot.missions[1].priority = MissionPriority::High;
        snapshot.missions[2].priority = MissionPriority::High;
        evaluate();
    }

    void evaluate() {
        estimates.clear();
        const auto prepared = MissionPlanner{}.prepare_candidates(snapshot).value();
        for (const auto& candidate : prepared.candidates)
            estimates.push_back({snapshot.id, candidate, ApproachCost{2s, 1.0}});
    }

    auto review() const {
        return MissionPlanner{}.review_confirmed(snapshot, estimates, confirmed);
    }
};

TEST_CASE("A group can cause at most one skip per waiting mission", "[skips]") {
    Distribution group;
    group.snapshot.missions.front().requirements.steps.front().arrivals.push_back({"B", {}});
    group.evaluate();
    const auto review = group.review().value();
    CHECK(review.source == group.snapshot.id);
    CHECK(review.skips == std::vector<SkipUpdate>{{"M1", QueueTime{5s}, 1}});
    std::ranges::reverse(group.snapshot.missions);
    std::ranges::reverse(group.estimates);
    std::ranges::reverse(group.confirmed.assignments);
    CHECK(group.review().value() == review);
}

TEST_CASE("Only applied assignments count, including a partially applied group", "[skips]") {
    Distribution group;
    group.snapshot.missions[0].requested_robot_id = "R2";
    group.snapshot.missions[2].requested_robot_id = "R2";
    group.evaluate();
    group.confirmed.assignments.resize(1);
    CHECK(group.review().value().skips.empty());
    group.confirmed.assignments.clear();
    CHECK(group.review().value().skips.empty());

    group.confirmed.assignments.push_back(pair_for("M3", "R2"));
    CHECK(group.review().value().skips == std::vector<SkipUpdate>{
        {"M1", QueueTime{5s}, 1}, {"M2", QueueTime{}, 1}});
}

TEST_CASE("Replay is idempotent and only a second distribution protects the mission", "[skips]") {
    Distribution group;
    auto& waiting = group.snapshot.missions.front();
    const auto first = group.review().value();
    REQUIRE(first.skips.size() == 1);
    CHECK(waiting.confirmed_skips == 0);
    group.confirmed.assignments.push_back(group.confirmed.assignments.front());
    CHECK(group.review().value() == first);

    waiting.confirmed_skips = first.skips.front().confirmed_skips;
    ++group.snapshot.id.sequence;
    group.snapshot.missions[1].mission_id = "M4";
    group.snapshot.missions[2].mission_id = "M5";
    group.evaluate();
    CHECK(group.review() == std::unexpected(PlanningError::SnapshotMismatch));
    const auto queue = [&] { return MissionPlanner{}.prepare_candidates(group.snapshot).value().queue; };
    CHECK(queue().back().rank.tier == QueueTier::Normal);
    group.confirmed = {group.snapshot.id, {pair_for("M4", "R1"), pair_for("M5", "R2")}};
    const auto second = group.review().value();
    REQUIRE(second.skips.size() == 1);
    CHECK(second.skips.front().confirmed_skips == 2);
    CHECK(queue().back().rank.tier == QueueTier::Normal);

    waiting.confirmed_skips = second.skips.front().confirmed_skips;
    ++group.snapshot.id.sequence;
    CHECK(queue().front().rank.tier == QueueTier::Protected);
    CHECK(waiting.priority == MissionPriority::Normal);
}

TEST_CASE("After requeue, an old event cannot restore the preceding attempt's skips", "[skips]") {
    Distribution group;
    auto& mission = group.snapshot.missions.front();
    mission.confirmed_skips = 1;
    const auto old = group.review().value();
    mission.confirmed_skips = 0;
    mission.queued_at = group.snapshot.calculation_time;
    ++group.snapshot.id.sequence;
    group.evaluate();
    CHECK(group.review() == std::unexpected(PlanningError::SnapshotMismatch));
    group.confirmed.source = group.snapshot.id;
    const auto fresh = group.review().value();
    REQUIRE(fresh.skips.size() == 1);
    CHECK(fresh.skips.front().queued_at == QueueTime{30s});
    CHECK(fresh.skips.front().confirmed_skips == 1);
    CHECK(old.skips.at(0).queued_at != fresh.skips.front().queued_at);
}

TEST_CASE("An unverified or unavailable route is not a missed opportunity", "[skips]") {
    Distribution group;
    for (auto& estimate : group.estimates) {
        if (estimate.candidate.mission_id != "M1") continue;
        estimate.value = ApproachLowerBound{0ms};
    }
    CHECK(group.review().value().skips.empty());
    for (const auto issue : {EstimateIssue::Unknown, EstimateIssue::NoPathInWindow,
                             EstimateIssue::TemporarilyBlocked, EstimateIssue::SearchLimit}) {
        for (auto& estimate : group.estimates)
            if (estimate.candidate.mission_id == "M1") estimate.value = issue;
        CHECK(group.review().value().skips.empty());
    }
    std::erase_if(group.estimates, [](const auto& estimate) { return estimate.candidate.mission_id == "M1"; });
    CHECK(group.review().value().skips.empty());
}

TEST_CASE("An ineligible mission cannot gain skips from assignments to other robots", "[skips]") {
    Distribution group;
    SECTION("requested robot busy") {
        group.snapshot.missions[0].requested_robot_id = "R3";
        group.snapshot.robots.push_back(ready("R3"));
        group.snapshot.robots.back().availability = Availability::Busy;
    }
    SECTION("equipment missing") { group.snapshot.missions[0].requirements.required_equipment = {"fork"}; }
    SECTION("both pairs forbidden") {
        group.snapshot.pair_constraints = {{"M1", "R1", "restricted"}, {"M1", "R2", "restricted"}};
    }
    group.evaluate();
    CHECK(group.review().value().skips.empty());
}

TEST_CASE("A cost for a forbidden pair is not evidence that the mission could use that robot", "[skips]") {
    Distribution group;
    group.snapshot.pair_constraints.push_back({"M1", "R1", "restricted"});
    group.confirmed.assignments.resize(1);
    CHECK(group.review().value().skips == std::vector<SkipUpdate>{{"M3", QueueTime{}, 1}});
}

TEST_CASE("A verified route to a different arrival cannot confirm the selected one", "[skips]") {
    Distribution group;
    group.snapshot.missions[1].requirements.steps.front().arrivals.push_back({"B", {}});
    group.confirmed.assignments.front().arrival_node_id = "B";
    CHECK(group.review() == std::unexpected(PlanningError::InvalidConfirmation));
    group.evaluate();
    CHECK(group.review().value().skips == std::vector<SkipUpdate>{{"M1", QueueTime{5s}, 1}});
}

TEST_CASE("Every actual assignment needs an eligible and verified approach", "[skips]") {
    Distribution group;
    auto& first = group.confirmed.assignments.front();
    SECTION("unverified") {
        for (auto& estimate : group.estimates)
            if (estimate.candidate == first) estimate.value = ApproachLowerBound{1s};
    }
    SECTION("unknown arrival") { first.arrival_node_id = "missing"; }
    SECTION("two different missions on the same robot") { first.robot_id = "R2"; }
    SECTION("the same mission on two robots") { first.mission_id = "M3"; }
    SECTION("estimate for an excluded pair") {
        group.snapshot.missions[1].requested_robot_id = "R2";
    }
    CHECK(group.review() == std::unexpected(PlanningError::InvalidConfirmation));
}

TEST_CASE("A review rejects a stale source and invalid estimates without partial updates", "[skips]") {
    Distribution group;
    auto error = PlanningError::SnapshotMismatch;
    SECTION("different map") { group.confirmed.source.map_id = "other"; }
    SECTION("old map revision") { --group.confirmed.source.map_version; }
    SECTION("old estimate") { --group.estimates.back().source.sequence; }
    SECTION("invalid distance") {
        group.estimates.back().value = ApproachCost{0ms, -1.0};
        error = PlanningError::InvalidEstimate;
    }
    SECTION("repeated estimate") {
        group.estimates.push_back(group.estimates.back());
        error = PlanningError::DuplicateEstimate;
    }
    CHECK(group.review() == std::unexpected(error));
}

TEST_CASE("No one is passed over when all twenty jobs are assigned", "[skips]") {
    Distribution group;
    group.snapshot.robots.clear();
    group.snapshot.missions.clear();
    group.confirmed.assignments.clear();
    for (int i = 1; i <= 30; ++i) {
        const auto robot_id = "R" + std::to_string(i);
        group.snapshot.robots.push_back(ready(robot_id));
        if (i > 20) continue;
        const auto job_id = "M" + std::to_string(i);
        group.snapshot.missions.push_back(job(job_id));
        group.confirmed.assignments.push_back(pair_for(job_id, robot_id));
    }
    group.evaluate();
    REQUIRE(group.estimates.size() == 600);
    CHECK(group.review().value().skips.empty());
}

TEST_CASE("A saturated skip count cannot wrap and remove protection", "[skips]") {
    Distribution group;
    group.snapshot.missions.front().confirmed_skips = std::numeric_limits<std::size_t>::max();
    CHECK(group.review().value().skips.at(0).confirmed_skips == std::numeric_limits<std::size_t>::max());
}

} // namespace
