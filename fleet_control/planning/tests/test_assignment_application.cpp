#include "AssignmentFixture.hpp"

namespace fleet_control::planning::assignment_test {

TEST_CASE("Only applied pairs leave the queue and make their robots busy") {
    PlanningRegistry registry;
    auto& map = parallel(registry);
    const auto result = choose(map);
    auto pairs = proposed(result);
    REQUIRE(pairs.size() == 2);
    pairs.pop_back();
    const auto changes = map.apply_assignments(result, fixture::arrival, pairs).value();
    REQUIRE(changes.bindings.size() == 1);
    CHECK(changes.bindings.front().mission.mission_id == "M1");
    CHECK(changes.bindings.front().assignment.candidate == pairs.front());
    CHECK(changes.queue.skips.empty());
    CHECK(map.needs_review());
    CHECK(map.needs_assignment());
    CHECK(map.state() == traffic::PlanningState{});
    const auto next = map.begin(fixture::context).value();
    CHECK(next->id().sequence > changes.source.sequence);
    const auto& snapshot = next->inputs.assignments;
    REQUIRE(snapshot.missions.size() == 1);
    CHECK(snapshot.missions.front().mission_id == "M2");
    CHECK(snapshot.missions.front().confirmed_skips == 0);
    CHECK(snapshot.robots.at(0).availability == mission::Availability::Busy);
    CHECK(snapshot.robots.at(1).availability == mission::Availability::Ready);
    const auto& movements = next->inputs.traffic.movements;
    REQUIRE(movements.size() == 1);
    CHECK(movements.front().robot_id == pairs.front().robot_id);
    CHECK(movements.front().arrival_node_id == pairs.front().arrival_node_id);
}

TEST_CASE("A confirmed competing job accounts for one skip exactly once") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    map.set_queue({{request("M1", "B"), request("M2", "B")}, {}});
    const auto result = choose(map);
    auto pairs = proposed(result);
    REQUIRE(pairs.size() == 1);
    CHECK(pairs.front().mission_id == "M1");
    CHECK(result.metrics().timed_searches == 2);
    pairs.push_back(pairs.front());
    const auto accepted = map.apply_assignments(result, fixture::arrival, pairs).value();
    CHECK(accepted.bindings.size() == 1);
    CHECK(accepted.queue.skips == std::vector<mission::SkipUpdate>{{"M2", mission::QueueTime{10s}, 1}});
    fails_with(map.apply_assignments(result, fixture::arrival, pairs), MapFailure::OutdatedResult);
    const auto next = map.begin(fixture::context).value();
    CHECK(next->inputs.assignments.missions.at(0).confirmed_skips == 1);
}

TEST_CASE("Declined proposals never count as queue skips or busy robots") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    map.set_queue({{request("M1", "B"), request("M2", "B")}, {}});
    const auto result = choose(map);
    REQUIRE(proposed(result).size() == 1);
    const auto accepted = map.apply_assignments(result, fixture::arrival, {}).value();
    CHECK(accepted.bindings.empty());
    CHECK(accepted.queue.skips.empty());
    const auto next = map.begin(fixture::context).value();
    CHECK(next->inputs.assignments.robots.front().availability == mission::Availability::Ready);
    REQUIRE(next->inputs.assignments.missions.size() == 2);
    CHECK(next->inputs.assignments.missions.back().confirmed_skips == 0);
}

TEST_CASE("An unconfirmed lower bound cannot increase a skip counter") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    auto urgent = request("urgent", "C");
    urgent.priority = mission::MissionPriority::Critical;
    map.set_queue({{request("normal", "B"), urgent}, {}});
    const auto result = choose(map);
    const auto pairs = proposed(result);
    REQUIRE(pairs.size() == 1);
    CHECK(pairs.at(0).mission_id == "urgent");
    CHECK(result.metrics().timed_searches == 1);
    CHECK(map.apply_assignments(result, fixture::arrival, pairs).value().queue.skips.empty());
}

TEST_CASE("A receipt for another approach rejects the entire group before any mutation") {
    PlanningRegistry registry;
    auto& map = parallel(registry);
    const auto result = choose(map);
    auto pairs = proposed(result);
    REQUIRE(pairs.size() == 2);
    pairs.back().arrival_node_id = "B";
    const auto applied = map.apply_assignments(result, fixture::arrival, pairs);
    REQUIRE_FALSE(applied.has_value());
    CHECK(std::get<mission::PlanningError>(applied.error().reason) == mission::PlanningError::InvalidConfirmation);
    const auto next = map.begin(fixture::context).value();
    CHECK(next->inputs.assignments.missions.size() == 2);
    CHECK(next->inputs.assignments.robots.front().availability == mission::Availability::Ready);
}

TEST_CASE("The map rechecks live inputs before binding a robot") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    const auto result = choose(map);
    const auto pairs = proposed(result);
    REQUIRE(pairs.size() == 1);
    auto now = fixture::arrival;
    SECTION("cancelled job") { map.set_queue({}); }
    SECTION("requeued with the same id") {
        auto next = request("M", "B");
        next.queued_at += 1s;
        map.set_queue({{next}, {}});
    }
    SECTION("a new profile revision") { map.stage(prepare(revision)).value(); }
    SECTION("lost access") { map.set_access("R6", {mission::Availability::Busy, "OTHER", {}}).value(); }
    SECTION("expired State") { now.elapsed += 401ms; }
    SECTION("equipment changed") {
        auto next = fixture::reading(11);
        next.robot.motion.geometry->device_height_m = 0.4;
        CHECK(publish(map, next) == snapshots::Change::Updated);
    }
    SECTION("charging started") {
        auto next = fixture::reading(11);
        next.facts.charging = true;
        publish(map, next);
    }
    SECTION("queue protection deadline crossed") { now.wall += 49s; }
    SECTION("a new stationary obstacle") { place(map, "R7", "C"); }
    fails_with(map.apply_assignments(result, now, pairs), MapFailure::OutdatedResult);
    CHECK_FALSE(map.running());
    CHECK(map.needs_review());
    CHECK(map.state() == traffic::PlanningState{});
}

TEST_CASE("An unchanged observation can refresh the robot without discarding the active assignment") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    const auto result = choose(map);
    const auto pairs = proposed(result);
    REQUIRE(publish(map, fixture::reading(11)) == snapshots::Change::Refreshed);
    REQUIRE(map.apply_assignments(result, fixture::arrival, pairs).has_value());
    CHECK_FALSE(map.needs_assignment());
    CHECK(map.needs_review());
}

TEST_CASE("A map replacement and an assignment never share a calculation") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    map.stage(prepare(revision)).value();
    fails_with(map.begin_assignment(fixture::context, policy), MapFailure::OutdatedEnvironment);
    CHECK_FALSE(map.needs_assignment());
    const auto replacement = map.begin_replacement(fixture::context).value();
    fails_with(map.begin_assignment(fixture::context, policy), MapFailure::Running);
    map.finish(replacement->assess({256}), fixture::arrival.elapsed).value();
    REQUIRE(map.needs_assignment());
    const auto work = map.begin_assignment(fixture::context, policy).value();
    CHECK(work->id().environment == revision);
    CHECK(map.abandon_assignment(work));
}

TEST_CASE("A result from another owner cannot close a task even with identical map and sequence") {
    PlanningRegistry first, second;
    auto& a = queued(first);
    auto& b = queued(second);
    const auto proposal = choose(a);
    const auto own = choose(b);
    const auto pairs = proposed(proposal);
    fails_with(b.apply_assignments(proposal, fixture::arrival, pairs), MapFailure::OutdatedResult);
    REQUIRE(b.running());
    REQUIRE(b.apply_assignments(own, fixture::arrival, pairs).has_value());
}

TEST_CASE("Assignment preserves an existing base and filters the robot on its active order") {
    PlanningRegistry registry;
    auto& map = add(registry);
    driving(map);
    review(map);
    const auto prior = map.state();
    map.set_queue({{request("next", "C", "R6")}, {}});
    const auto result = choose(map);
    REQUIRE(result.selection().has_value());
    CHECK(result.selection()->assignments.empty());
    CHECK(result.selection()->waiting.front().reason == mission::WaitReason::RequestedRobotUnavailable);
    REQUIRE(map.apply_assignments(result, fixture::arrival, {}).has_value());
    CHECK(map.state() == prior);
    REQUIRE(map.state().reservations.robots.at("R6").route.has_value());
    CHECK(map.state().reservations.robots.at("R6").route->base_end == 1);
}

TEST_CASE("A binding survives another idle State and a repeated readiness update until explicitly released") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    const auto result = choose(map);
    const auto changes = map.apply_assignments(result, fixture::arrival, proposed(result)).value();
    REQUIRE(map.binding("R6"));
    CHECK(map.binding("R6")->mission.mission_id == "M");
    map.set_access("R6", fixture::available()).value();
    publish(map, fixture::reading(11));
    map.set_queue({{request("other", "C")}, {}});
    const auto blocked = choose(map);
    CHECK(proposed(blocked).empty());
    REQUIRE(map.apply_assignments(blocked, fixture::arrival, {}).has_value());
    auto stale = changes.source;
    ++stale.sequence;
    fails_with(map.release_assignment("R6", stale), MapFailure::WrongAssignment);
    REQUIRE(map.release_assignment("R6", changes.source).has_value());
    CHECK_FALSE(map.binding("R6"));
    REQUIRE(map.needs_assignment());
    CHECK(proposed(choose(map)).at(0).mission_id == "other");
}

TEST_CASE("An assigned mission cannot be reintroduced for a second robot or start another mission's order") {
    PlanningRegistry registry;
    auto& map = queued(registry);
    const auto result = choose(map);
    const auto changes = map.apply_assignments(result, fixture::arrival, proposed(result)).value();
    place(map, "R7", "C");
    map.set_queue({{request("M", "C", "R7")}, {}});
    fails_with(map.begin_assignment(fixture::context, policy), MapFailure::AlreadyAssigned);
    snapshots::Observation sample{fixture::reading(), 1, 1900ms};
    auto move = fixture::drive(sample);
    move.mission_id = "another";
    fails_with(map.record_move(move), MapFailure::WrongAssignment);
    move.mission_id = "M";
    REQUIRE(map.record_move(move).has_value());
    fails_with(map.release_assignment("R6", changes.source), MapFailure::UnconfirmedStop);
}

TEST_CASE("Extending an active order alone does not wake a settled work queue") {
    PlanningRegistry registry;
    auto& map = add(registry);
    auto move = driving(map);
    map.set_queue({{request("next", "C", "R6")}, {}});
    const auto result = choose(map);
    REQUIRE(map.apply_assignments(result, fixture::arrival, {}).has_value());
    REQUIRE_FALSE(map.needs_assignment());
    move.issued.edges.push_back("bc");
    ++move.issued.base_end;
    ++move.order_update;
    ++move.issued.id.revision;
    REQUIRE(map.record_move(move).has_value());
    CHECK(map.needs_review());
    CHECK_FALSE(map.needs_assignment());
}

} // namespace fleet_control::planning::assignment_test
