#include "AssignmentCase.hpp"

#include <algorithm>
#include <chrono>

namespace {

using namespace test_fleet;
using namespace std::chrono_literals;

void expect_request(const AssignmentResult& result, EstimateRequest kind, std::vector<Candidate> expected) {
    REQUIRE(result.status == AssignmentStatus::NeedsEstimates);
    CHECK(result.estimate_request == kind);
    CHECK(result.estimates_needed == expected);
    CHECK(result.assignments.empty());
}

TEST_CASE("One free robot is refined at a time until the best reachable approach is verified", "[estimation]") {
    AssignmentCase data(1, 3);
    data.route(1, 1, 0ms).value = ApproachLowerBound{1s};
    data.route(1, 2, 0ms).value = ApproachLowerBound{6s};
    data.route(1, 3, 0ms).value = ApproachLowerBound{30s};
    auto& routes = data.estimates;
    expect_request(data.solve(), EstimateRequest::WithTraffic, {routes[0].candidate});
    SECTION("the direct route is delayed by traffic") { routes[0].value = ApproachCost{22s, 2}; }
    SECTION("the direct route is blocked") { routes[0].value = EstimateIssue::TemporarilyBlocked; }
    SECTION("no route inside this window") { routes[0].value = EstimateIssue::NoPathInWindow; }
    expect_request(data.solve(), EstimateRequest::WithTraffic, {routes[1].candidate});
    routes[1].value = ApproachCost{8s, 12};
    const auto result = data.solve();
    REQUIRE(result.status == AssignmentStatus::Complete);
    CHECK(result.estimate_request == EstimateRequest::None);
    CHECK(result.estimates_needed.empty());
    REQUIRE(pairs(result) == std::vector<std::string>{"M1/R2"});
    CHECK(result.assignments.front().approach.time == 8s);
    CHECK(result.assignments.front().approach.empty_distance_m == 12);
}

TEST_CASE("Pending data has no invented time and is collected before traffic refinement", "[estimation]") {
    AssignmentCase data(1, 3);
    data.route(1, 1, 0ms);
    data.route(1, 2, 0ms).value = ApproachLowerBound{10s};
    SECTION("missing") {}
    SECTION("unknown") { data.route(1, 3, 0ms).value = EstimateIssue::Unknown; }
    SECTION("search stopped early") { data.route(1, 3, 0ms).value = EstimateIssue::SearchLimit; }
    expect_request(data.solve(), EstimateRequest::Initial, {{"M1", "R3", "source", "A"}});
}

TEST_CASE("Only eligible arrivals can trigger initial and detailed queries", "[estimation]") {
    AssignmentCase data(1, 3);
    data.mission(1).requested_robot_id = "R2";
    data.route(1, 1, 0ms).value = ApproachLowerBound{0ms};
    const Candidate target{"M1", "R2", "source", "A"};
    expect_request(data.solve(), EstimateRequest::Initial, {target});
    data.route(1, 2, 0ms).value = ApproachLowerBound{20s};
    expect_request(data.solve(), EstimateRequest::WithTraffic, {target});
    data.estimates.back().value = ApproachCost{22s, 2};
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R2"});
}

TEST_CASE("A slower bound cannot force a query, but a shorter empty trip at equal time can", "[estimation]") {
    AssignmentCase data(1, 2);
    data.route(1, 1, 5s, 9);
    data.route(1, 2, 0ms).value = ApproachLowerBound{5001ms};
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R1"});
    data.estimates[1].value = ApproachLowerBound{5s};
    expect_request(data.solve(), EstimateRequest::WithTraffic, {data.estimates[1].candidate});
    data.estimates[1].value = ApproachCost{5s, 4};
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R2"});
}

TEST_CASE("A possible tie is settled by stable robot ID even at zero distance", "[estimation]") {
    AssignmentCase data(1, 2);
    data.route(1, 1, 0ms).value = ApproachLowerBound{0ms};
    data.route(1, 2, 0ms);
    expect_request(data.solve(), EstimateRequest::WithTraffic, {data.estimates[0].candidate});
    data.estimates[0].value = ApproachCost{0ms, 0};
    data.estimates[1].value = ApproachLowerBound{0ms};
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R1"});
}

TEST_CASE("A single pair refines one physical arrival and reconsiders the others", "[estimation]") {
    AssignmentCase data(1, 1);
    data.mission(1).requirements.steps.front().arrivals = {{"C", {}}, {"A", {}}, {"B", {}}};
    data.route(1, 1, 0ms, 0, "C").value = ApproachLowerBound{10s};
    data.route(1, 1, 0ms, 0, "A").value = ApproachLowerBound{1s};
    data.route(1, 1, 0ms, 0, "B").value = ApproachLowerBound{1s};
    expect_request(data.solve(), EstimateRequest::WithTraffic, {data.estimates[1].candidate});
    data.estimates[1].value = ApproachCost{1s, 2};
    expect_request(data.solve(), EstimateRequest::WithTraffic, {data.estimates[2].candidate});
    data.estimates[2].value = ApproachCost{1s, 1};
    const auto result = data.solve();
    REQUIRE(result.assignments.size() == 1);
    CHECK(result.assignments[0].candidate.arrival_node_id == "B");
}

TEST_CASE("Refinement uses global cost and can replace a previously verified pair", "[estimation]") {
    AssignmentCase data(2, 2);
    data.route(1, 1, 0ms).value = ApproachLowerBound{1s};
    data.route(1, 2, 0ms).value = ApproachLowerBound{4s};
    data.route(2, 1, 0ms).value = ApproachLowerBound{3s};
    data.route(2, 2, 0ms).value = ApproachLowerBound{2s};
    auto& routes = data.estimates;
    expect_request(data.solve(), EstimateRequest::WithTraffic, {routes[0].candidate, routes[3].candidate});
    routes[0].value = ApproachCost{1s, 1};
    routes[3].value = ApproachCost{7s, 3};
    expect_request(data.solve(), EstimateRequest::WithTraffic, {routes[1].candidate, routes[2].candidate});
    routes[1].value = ApproachCost{4s, 6};
    expect_request(data.solve(), EstimateRequest::WithTraffic, {routes[2].candidate});
    routes[2].value = ApproachCost{3s, 5};
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R2", "M2/R1"});
}

TEST_CASE("An unverified alternative can win a group tie on aggregate distance", "[estimation]") {
    AssignmentCase data(2, 2);
    data.route(1, 1, 4s, 3);
    data.route(1, 2, 0ms).value = ApproachLowerBound{2s};
    data.route(2, 1, 4s, 4);
    data.route(2, 2, 2s, 2);
    expect_request(data.solve(), EstimateRequest::WithTraffic, {data.estimates[1].candidate});
    data.estimates[1].value = ApproachCost{2s, 2};
    CHECK(pairs(data.solve()) == std::vector<std::string>{"M1/R1", "M2/R2"});
}

TEST_CASE("A batch orders refinement by rank, then distinct robots and then queue order", "[estimation]") {
    AssignmentCase data(5, 5);
    data.mission(5).priority = MissionPriority::Critical;
    data.mission(4).confirmed_skips = 2;
    data.mission(3).requirements.steps.front().arrivals = {{"A", {}}, {"B", {}}, {"C", {}}};
    data.snapshot.pair_constraints = {{"M3", "R1", "other"}, {"M3", "R2", "other"},
                                      {"M3", "R4", "other"}, {"M3", "R5", "other"}};
    const auto candidates = MissionPlanner{}.prepare_candidates(data.snapshot).value().candidates;
    for (const auto& pair : candidates) {
        const auto best = pair.mission_id.at(1) == pair.robot_id.at(1);
        data.estimates.push_back({data.snapshot.id, pair, ApproachLowerBound{best ? 1s : 4s}});
    }
    const std::vector<Candidate> expected{
        {"M5", "R5", "source", "A"}, {"M4", "R4", "source", "A"}, {"M3", "R3", "source", "A"},
        {"M1", "R1", "source", "A"}, {"M2", "R2", "source", "A"}};
    expect_request(data.solve(), EstimateRequest::WithTraffic, expected);
    std::ranges::reverse(data.estimates);
    std::ranges::reverse(data.snapshot.robots);
    std::ranges::reverse(data.snapshot.missions);
    expect_request(data.solve(), EstimateRequest::WithTraffic, expected);
}

TEST_CASE("A protected addressed job keeps its robot, unless critical work wins", "[estimation]") {
    AssignmentCase data(2, 1);
    data.mission(2).confirmed_skips = 2;
    data.mission(2).requested_robot_id = "R1";
    data.route(1, 1, 1ms);
    data.route(2, 1, 0ms).value = ApproachLowerBound{1h};
    expect_request(data.solve(), EstimateRequest::WithTraffic, {data.estimates[1].candidate});
    data.mission(1).priority = MissionPriority::Critical;
    const auto result = data.solve();
    CHECK(pairs(result) == std::vector<std::string>{"M1/R1"});
    REQUIRE(result.waiting.size() == 1);
    CHECK(result.waiting[0].reason == WaitReason::HigherPriority);
    CHECK(data.mission(2).confirmed_skips == 2);
    const ConfirmedAssignments applied{result.source, {result.assignments[0].candidate}};
    CHECK(MissionPlanner{}.review_confirmed(data.snapshot, data.estimates, applied).value().skips.empty());
}

TEST_CASE("Lower bounds are tied to the snapshot and cannot establish a confirmed assignment", "[estimation]") {
    AssignmentCase data(1, 1);
    data.route(1, 1, 0ms).value = ApproachLowerBound{std::chrono::milliseconds::max()};
    const auto request = data.solve();
    expect_request(request, EstimateRequest::WithTraffic, {data.estimates.front().candidate});
    const ConfirmedAssignments applied{request.source, request.estimates_needed};
    CHECK(MissionPlanner{}.review_confirmed(data.snapshot, data.estimates, applied) ==
          std::unexpected(PlanningError::InvalidConfirmation));
    ++data.snapshot.id.sequence;
    CHECK(MissionPlanner{}.assign(data.snapshot, data.estimates) == std::unexpected(PlanningError::SnapshotMismatch));
}

} // namespace
