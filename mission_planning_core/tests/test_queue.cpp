#include "Fleet.hpp"

#include <algorithm>
#include <chrono>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

MissionRequest waiting(std::string id, MissionPriority priority, QueueTime since, std::size_t skips = 0) {
    auto entry = job(std::move(id));
    entry.priority = priority;
    entry.queued_at = since;
    entry.confirmed_skips = skips;
    return entry;
}

std::vector<std::string> ordered_ids(const CandidateSet& prepared) {
    std::vector<std::string> ids;
    for (const auto& entry : prepared.queue) ids.push_back(entry.mission_id);
    return ids;
}

TEST_CASE("Critical work precedes protection and ordinary levels regardless of source order", "[queue]") {
    Fleet fleet;
    auto& snapshot = fleet.snapshot;
    snapshot.calculation_time = QueueTime{100s};
    snapshot.missions = {
        waiting("low", MissionPriority::Low, QueueTime{65s}),
        waiting("protected", MissionPriority::Low, QueueTime{50s}, 2),
        waiting("normal", MissionPriority::Normal, QueueTime{70s}),
        waiting("urgent", MissionPriority::Critical, QueueTime{99s}),
        waiting("high", MissionPriority::High, QueueTime{97s}),
        waiting("oldest", MissionPriority::Normal, QueueTime{10s}),
        waiting("old-critical", MissionPriority::Critical, QueueTime{20s}, 3)
    };

    const auto prepared = fleet.candidates();
    REQUIRE(prepared.candidates.size() == snapshot.missions.size());
    CHECK(ordered_ids(prepared) == std::vector<std::string>{
        "old-critical", "urgent", "oldest", "protected", "high", "normal", "low"});
    REQUIRE(prepared.queue.size() == 7);
    CHECK(prepared.queue[0].rank == prepared.queue[1].rank);
    CHECK(prepared.queue[1].rank.tier == QueueTier::Critical);
    CHECK(prepared.queue[2].rank < prepared.queue[3].rank);
    CHECK(prepared.queue[3].rank.tier == QueueTier::Protected);
    CHECK(prepared.queue[4].rank.tier == QueueTier::High);
    CHECK(prepared.queue[5].rank.tier == QueueTier::Normal);
    CHECK(prepared.queue[6].rank.tier == QueueTier::Low);
    std::ranges::reverse(snapshot.missions);
    CHECK(fleet.candidates().queue == prepared.queue);
    CHECK(fleet.candidates().candidates == prepared.candidates);
}

TEST_CASE("Time and skip protection have independent inclusive thresholds", "[queue]") {
    Fleet fleet;
    auto& request = fleet.mission();
    request.queued_at = QueueTime{10s};
    request.confirmed_skips = 1;
    fleet.snapshot.calculation_time = QueueTime{70s - 1ms};
    CHECK(fleet.candidates().queue.at(0).rank.tier == QueueTier::Normal);

    SECTION("exactly sixty seconds") { fleet.snapshot.calculation_time += 1ms; }
    SECTION("second skip before the timeout") { ++request.confirmed_skips; }
    SECTION("more than two skips") { request.confirmed_skips = 3; }
    const auto rank = fleet.candidates().queue.at(0).rank;
    CHECK(rank.tier == QueueTier::Protected);
    CHECK(rank.protected_queued_at == request.queued_at);
    CHECK(request.priority == MissionPriority::Normal);
}

TEST_CASE("Control can change one protection threshold without changing the other", "[queue]") {
    Fleet fleet;
    fleet.snapshot.calculation_time = QueueTime{5s};
    fleet.mission().confirmed_skips = 1;
    const auto rank = [&](PlanningOptions settings) {
        return MissionPlanner{}.prepare_candidates(fleet.snapshot, settings).value().queue.at(0).rank.tier;
    };
    CHECK(rank({2, 5s}) == QueueTier::Protected);
    CHECK(rank({1, 6s}) == QueueTier::Protected);
    CHECK(rank({2, 5001ms}) == QueueTier::Normal);
    CHECK(rank({0, 10s}) == QueueTier::Protected);
    CHECK(rank({2, 0ms}) == QueueTier::Protected);
    CHECK(rank({}) == QueueTier::Normal);
}

TEST_CASE("A protected mission with no available robot does not block unrelated work", "[queue]") {
    Fleet fleet;
    fleet.mission().requested_robot_id = "R2";
    fleet.snapshot.calculation_time = QueueTime{60s};
    fleet.snapshot.missions.push_back(waiting("M2", MissionPriority::High, QueueTime{59s}));
    const auto result = fleet.candidates();
    CHECK(result.queue.at(0).rank.tier == QueueTier::Protected);
    CHECK(result.candidates == std::vector<Candidate>{{"M2", "R1", "source", "A"}});
    fleet.snapshot.robots.clear();
    const auto nobody = fleet.candidates();
    CHECK(nobody.candidates.empty());
    CHECK(nobody.queue == result.queue);
    CHECK(fleet.mission().confirmed_skips == 0);
}

TEST_CASE("Address, queue time and ID resolve ties without changing the primary rank", "[queue]") {
    Fleet fleet;
    auto& snapshot = fleet.snapshot;
    snapshot.calculation_time = QueueTime{45s};
    snapshot.missions = {
        waiting("B", MissionPriority::Normal, QueueTime{20s}),
        waiting("A", MissionPriority::Normal, QueueTime{20s}),
        waiting("Z", MissionPriority::Normal, QueueTime{5s}),
        waiting("X", MissionPriority::Normal, QueueTime{40s})
    };
    snapshot.missions.back().requested_robot_id = "R1";
    const auto prepared = fleet.candidates();
    CHECK(ordered_ids(prepared) == std::vector<std::string>{"X", "Z", "A", "B"});
    for (const auto& entry : prepared.queue) CHECK(entry.rank == prepared.queue.front().rank);

    snapshot.missions.front().priority = MissionPriority::High;
    CHECK(ordered_ids(fleet.candidates()) == std::vector<std::string>{"B", "X", "Z", "A"});
    snapshot.calculation_time = QueueTime{120s};
    const auto protected_jobs = fleet.candidates();
    CHECK(ordered_ids(protected_jobs) == std::vector<std::string>{"Z", "A", "B", "X"});
    CHECK(protected_jobs.queue.at(1).rank == protected_jobs.queue.at(2).rank);
}

TEST_CASE("Repeated calculations retain history and a new queue attempt starts from Control data", "[queue]") {
    Fleet fleet;
    fleet.snapshot.calculation_time = QueueTime{120s};
    fleet.mission().confirmed_skips = 2;
    fleet.mission().requested_robot_id = "R1";
    const auto first = fleet.candidates();
    CHECK(first.queue.at(0).rank.tier == QueueTier::Protected);
    for (int repeat = 0; repeat < 3; ++repeat) {
        CHECK(fleet.candidates().queue == first.queue);
        const auto pending = MissionPlanner{}.assign(fleet.snapshot).value();
        CHECK(pending.status == AssignmentStatus::NeedsEstimates);
        CHECK(pending.assignments.empty());
    }
    CHECK(fleet.mission().confirmed_skips == 2);
    ++fleet.snapshot.id.sequence;
    fleet.mission().queued_at = fleet.snapshot.calculation_time;
    fleet.mission().confirmed_skips = 0;
    CHECK(fleet.candidates().queue.at(0).rank.tier == QueueTier::Normal);
    CHECK(fleet.mission().requested_robot_id == "R1");
}

TEST_CASE("Queue age comparisons do not overflow at the bounds of the clock", "[queue]") {
    Fleet fleet;
    fleet.snapshot.calculation_time = QueueTime::max();
    fleet.mission().queued_at = QueueTime::min();
    CHECK(fleet.candidates().queue.at(0).rank.tier == QueueTier::Protected);
    fleet.mission().queued_at = QueueTime::max() - 1ms;
    CHECK(fleet.candidates().queue.at(0).rank.tier == QueueTier::Normal);
}

TEST_CASE("Invalid priority or queue data cannot silently promote a mission", "[queue]") {
    Fleet fleet;
    PlanningOptions options;
    auto error = PlanningError::InvalidQueueTime;
    SECTION("future queue time") { fleet.mission().queued_at = QueueTime{1ms}; }
    SECTION("invalid priority") {
        fleet.mission().priority = static_cast<MissionPriority>(99);
        error = PlanningError::InvalidPriority;
    }
    SECTION("negative wait threshold") {
        options.protection_after_wait = -1ms;
        error = PlanningError::InvalidProtectionThreshold;
    }
    const MissionPlanner planner;
    CHECK(planner.prepare_candidates(fleet.snapshot, options) == std::unexpected(error));
    CHECK(planner.assign(fleet.snapshot, {}, options) == std::unexpected(error));
}

} // namespace
