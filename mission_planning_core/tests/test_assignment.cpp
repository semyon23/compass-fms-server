#include "AssignmentCase.hpp"

#include <algorithm>
#include <limits>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

TEST_CASE("A flexible mission releases the only robot that can do the other job", "[assignment]") {
    AssignmentCase data(2, 2);
    data.mission(1).priority = MissionPriority::Critical;
    data.mission(2).requested_robot_id = "R1";
    data.route(1, 1, 1s);
    data.route(1, 2, 40s);
    data.route(2, 1, 3s);

    const auto result = data.solve();
    CHECK(result.status == AssignmentStatus::Complete);
    CHECK(result.source == data.snapshot.id);
    CHECK(pairs(result) == std::vector<std::string>{"M1/R2", "M2/R1"});
    CHECK(result.waiting.empty());
    CHECK(result.estimates_needed.empty());
}

TEST_CASE("The best sum beats the nearest robot for the first mission", "[assignment]") {
    AssignmentCase data(2, 2);
    data.route(1, 1, 1s);
    data.route(1, 2, 4s, 12);
    data.route(2, 1, 2s);
    data.route(2, 2, 40s);
    const auto result = data.solve();
    REQUIRE(pairs(result) == std::vector<std::string>{"M1/R2", "M2/R1"});
    CHECK(result.assignments.front().approach.time == 4s);
    CHECK(result.assignments.front().approach.empty_distance_m == 12);
    const ConfirmedAssignments applied{result.source, {result.assignments[0].candidate, result.assignments[1].candidate}};
    CHECK(MissionPlanner{}.review_confirmed(data.snapshot, data.estimates, applied).value().skips.empty());
}

TEST_CASE("Route cost cannot override a queue rank", "[assignment]") {
    AssignmentCase data(2, 1);
    data.mission(1).priority = MissionPriority::High;
    data.mission(2).priority = MissionPriority::Low;
    data.route(1, 1, 0ms);
    data.route(2, 1, std::chrono::milliseconds::max(), std::numeric_limits<double>::max());
    data.mission(2).confirmed_skips = 2;
    SECTION("protection beats high") {
        const auto result = data.solve();
        CHECK(pairs(result) == std::vector<std::string>{"M2/R1"});
        REQUIRE(result.waiting.size() == 1);
        CHECK(result.waiting.front().mission_id == "M1");
        CHECK(result.waiting.front().reason == WaitReason::HigherPriority);
    }
    SECTION("critical beats protection even for a distant robot") {
        data.mission(2).priority = MissionPriority::Critical;
        data.mission(1).confirmed_skips = 3;
        CHECK(pairs(data.solve()) == std::vector<std::string>{"M2/R1"});
    }
    SECTION("oldest protected job precedes more recent protected jobs") {
        data.snapshot.calculation_time = QueueTime{100s};
        data.mission(1).queued_at = QueueTime{1s};
        CHECK(pairs(data.solve()) == std::vector<std::string>{"M2/R1"});
    }
    SECTION("the options used for assignment control the same threshold") {
        CHECK(pairs(data.solve({3, 60s})) == std::vector<std::string>{"M1/R1"});
    }
}

TEST_CASE("Address, age and mission ID resolve only complete ties", "[assignment]") {
    AssignmentCase data(2, 1);
    data.snapshot.calculation_time = QueueTime{10s};
    data.mission(2).queued_at = QueueTime{5s};
    data.mission(2).requested_robot_id = "R1";
    data.route(1, 1, 2s, 1);
    data.route(2, 1, 2s, 1);
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M2/R1"});
    SECTION("time before address") { data.estimates[1].value = ApproachCost{2001ms, 0}; }
    SECTION("distance before address") { data.estimates[1].value = ApproachCost{2s, 2}; }
    SECTION("age when both are addressed") { data.mission(1).requested_robot_id = "R1"; }
    SECTION("mission ID when age is equal") {
        data.mission(2).requested_robot_id.reset();
        data.mission(2).queued_at = QueueTime{};
    }
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R1"});
}

TEST_CASE("Time and distance are summed independently without overflow or rounding away small trips", "[assignment]") {
    AssignmentCase data(2, 2);
    const auto longest = std::chrono::milliseconds::max();
    const auto far = std::numeric_limits<double>::max();
    data.route(1, 1, longest, far);
    data.route(1, 2, longest, far);
    data.route(2, 1, longest, 0);
    data.route(2, 2, longest, std::numeric_limits<double>::denorm_min());
    SECTION("equal time and a tiny distance difference after a huge common distance") {
        CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R2", "M2/R1"});
    }
    SECTION("one millisecond wins even for two huge distances") {
        data.estimates[3].value = ApproachCost{longest - 1ms, far};
        CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R1", "M2/R2"});
    }
}

TEST_CASE("Equal group solutions preserve mission, robot and approach IDs across permutations", "[assignment]") {
    AssignmentCase data(3, 2);
    for (int m = 1; m <= 3; ++m) {
        data.mission(m).requirements.steps.front().arrivals.push_back({"B", {}});
        for (int r = 1; r <= 2; ++r) {
            data.route(m, r, 1s, 1, "B");
            data.route(m, r, 1s, 1);
        }
    }
    for (int iteration = 0; iteration < 2; ++iteration) {
        const auto result = data.solve();
        REQUIRE(pairs(result) == std::vector<std::string>{"M1/R1", "M2/R2"});
        for (const auto& assignment : result.assignments) CHECK(assignment.candidate.arrival_node_id == "A");
        REQUIRE(result.waiting.size() == 1);
        CHECK(result.waiting.front().mission_id == "M3");
        CHECK(result.waiting.front().reason == WaitReason::RobotAssignedElsewhere);
        std::ranges::reverse(data.snapshot.robots);
        std::ranges::reverse(data.snapshot.missions);
        std::ranges::reverse(data.estimates);
    }
}

TEST_CASE("The selected arrival has the best time, distance and then stable ID", "[assignment]") {
    AssignmentCase data(1, 1);
    data.mission(1).requirements.steps.front().arrivals = {{"A", {}}, {"B", {}}, {"C", {}}};
    data.route(1, 1, 4s, 0);
    data.route(1, 1, 2s, 5, "B");
    data.route(1, 1, 2s, 2, "C");
    const auto result = data.solve();
    REQUIRE(result.assignments.size() == 1);
    CHECK(result.assignments.front().candidate.arrival_node_id == "C");
    CHECK(result.assignments.front().approach.empty_distance_m == 2);
}

TEST_CASE("Estimates cannot reintroduce a prohibited pair", "[assignment]") {
    AssignmentCase data(1, 2);
    data.route(1, 1, 0ms);
    data.route(1, 2, 4s);
    SECTION("busy") { data.snapshot.robots.front().availability = Availability::Busy; }
    SECTION("address") { data.mission(1).requested_robot_id = "R2"; }
    SECTION("explicit restriction") { data.snapshot.pair_constraints.push_back({"M1", "R1", "blocked"}); }
    SECTION("forbidden arrival") {
        data.mission(1).requirements.steps.front().arrivals.front().station.allowed_robot_ids =
            std::vector<std::string>{"R2"};
    }
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R2"});
}

TEST_CASE("No path and a temporary conflict leave unrelated verified missions assignable", "[assignment]") {
    AssignmentCase data(4, 1);
    data.mission(1).priority = MissionPriority::Critical;
    data.mission(4).requested_robot_id = "absent";
    data.route(1, 1, 0ms).value = EstimateIssue::NoPathInWindow;
    data.route(2, 1, 0ms).value = EstimateIssue::TemporarilyBlocked;
    data.route(3, 1, 0ms);
    const auto result = data.solve();
    CHECK(result.status == AssignmentStatus::Complete);
    CHECK(pairs(result) == std::vector<std::string>{"M3/R1"});
    REQUIRE(result.waiting.size() == 3);
    CHECK(result.waiting[0].reason == WaitReason::NoPathInWindow);
    CHECK(result.waiting[1].reason == WaitReason::TemporarilyBlocked);
    CHECK(result.waiting[2].reason == WaitReason::RequestedRobotUnavailable);
}

TEST_CASE("A pending critical estimate prevents an unverified allocation to a rival", "[assignment]") {
    AssignmentCase data(2, 1);
    data.mission(1).priority = MissionPriority::Critical;
    data.route(2, 1, 1s);
    SECTION("no estimate") {}
    SECTION("lower bound only") { data.route(1, 1, 0ms).value = ApproachLowerBound{1ms}; }
    SECTION("unknown") { data.route(1, 1, 0ms).value = EstimateIssue::Unknown; }
    SECTION("incomplete search") { data.route(1, 1, 0ms).value = EstimateIssue::SearchLimit; }
    const auto result = data.solve();
    CHECK(result.assignments.empty());
    CHECK(result.status == AssignmentStatus::NeedsEstimates);
    CHECK(result.estimates_needed == std::vector<Candidate>{{"M1", "R1", "source", "A"}});
    CHECK(data.mission(1).confirmed_skips == 0);
}

} // namespace
