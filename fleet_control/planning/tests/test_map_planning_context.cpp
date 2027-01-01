#include "MapFixture.hpp"

namespace fleet_control::planning::maps_test {

TEST_CASE("A registry keeps the active environment when a duplicate or an empty map arrives") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    CHECK(registry.find("annex") == nullptr);
    fails_with(registry.add(prepare(updated)), MapFailure::DuplicateMap);
    fails_with(registry.add(traffic::TrafficPlanner{}.prepare_environment({"empty", 1, 1}).value()),
               MapFailure::InvalidEnvironment);
    CHECK(registry.find("floor") == &floor);
    CHECK(floor.environment().id == original);
}

TEST_CASE("Two maps can finish in reverse order without sharing queues, deadlines or reservations") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    auto& annex = add(registry, {"annex", 7, 2});
    driving(floor);
    park(annex);
    snapshots::MissionQueue queue;
    queue.missions.emplace_back().mission_id = "job";
    annex.set_queue(queue);
    const auto a = floor.begin(fixture::context).value();
    const auto b = annex.begin(fixture::context).value();
    CHECK(a->id().sequence == 1);
    CHECK(b->id().sequence == 1);
    CHECK(a->inputs.assignments.missions.empty());
    REQUIRE(b->inputs.assignments.missions.size() == 1);
    CHECK(b->inputs.assignments.missions.front().mission_id == "job");
    CHECK(b->inputs.assignments.id.map_id == "annex");
    fails_with(floor.begin(fixture::context), MapFailure::Running);
    const auto second = b->assess({256});
    fails_with(floor.finish(second, 2s), MapFailure::OutdatedResult);
    REQUIRE(floor.running());
    REQUIRE(annex.finish(second, 2s).has_value());
    CHECK_FALSE(floor.review_at());
    CHECK(annex.review_at().has_value());
    CHECK_FALSE(floor.state().last_applied);
    REQUIRE(floor.finish(a->assess({256}), 2s).has_value());
    CHECK(floor.state().reservations.robots.at("R6").route.has_value());
    CHECK_FALSE(annex.state().reservations.robots.at("R6").route);
    CHECK(floor.current(a->id()));
    CHECK_FALSE(floor.current(b->id()));
    CHECK(annex.current(b->id()));
    const auto other = annex.state();
    const auto next = review(floor);
    CHECK(next->id().sequence == 2);
    CHECK(annex.state() == other);
}

TEST_CASE("Map updates never mutate a snapshot that a worker already holds") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    const auto old = floor.begin(fixture::context).value();
    auto next = fixture::reading(11);
    next.facts.node_id = "B";
    next.facts.position.x = 4.;
    CHECK(publish(floor, next) == snapshots::Change::Updated);
    CHECK(floor.needs_review());
    CHECK(old->inputs.traffic.robots.front().node_id == "A");
    CHECK(old->inputs.assignments.robots.front().start_node_id == "A");
    fails_with(floor.finish(old->assess({256}), 2s), MapFailure::OutdatedResult);
    CHECK_FALSE(floor.running());
    CHECK_FALSE(floor.state().last_applied);
    const auto fresh = review(floor);
    CHECK(fresh->inputs.traffic.robots.front().node_id == "B");
    CHECK(fresh->inputs.assignments.robots.front().start_node_id == "B");
    CHECK(floor.current(fresh->id()));
}

TEST_CASE("Duplicates, late messages and fresh unchanged facts do not restart a map calculation") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    const auto job = floor.begin(fixture::context).value();
    CHECK(publish(floor, fixture::reading(10)) == snapshots::Change::Duplicate);
    CHECK(publish(floor, fixture::reading(9)) == snapshots::Change::OutOfOrder);
    CHECK(publish(floor, fixture::reading(11)) == snapshots::Change::Refreshed);
    REQUIRE(floor.finish(job->assess({256}), 2s).has_value());
    CHECK(floor.current(job->id()));
    CHECK(floor.observation("R6")->sequence == 2);
    CHECK(job->inputs.traffic.robots.front().stationary->sequence == 1);
}

TEST_CASE("An abandoned or repeated calculation cannot complete a different run") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    const auto first = floor.begin(fixture::context).value();
    REQUIRE(floor.abandon(first->id()));
    const auto next = floor.begin(fixture::context).value();
    CHECK_FALSE(floor.abandon(first->id()));
    fails_with(floor.finish(first->assess({256}), 2s), MapFailure::OutdatedResult);
    REQUIRE(floor.running());
    const auto result = next->assess({256});
    REQUIRE(floor.finish(result, 2s).has_value());
    fails_with(floor.finish(result, 2s), MapFailure::OutdatedResult);
    CHECK(floor.current(next->id()));
}

TEST_CASE("A rejected live update cannot silently remove a robot or renew its last position") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    review(floor);
    const auto prior = floor.state();
    auto invalid = fixture::reading(11);
    invalid.robot.motion.geometry->heading_rad.reset();
    REQUIRE_FALSE(floor.observe(invalid, fixture::arrival, 500ms).has_value());
    CHECK(floor.observation("R6") == nullptr);
    CHECK(publish(floor, fixture::reading()) == snapshots::Change::Duplicate);
    fails_with(floor.begin(fixture::context), MapFailure::UnverifiedRobot);
    CHECK(floor.state() == prior);
    publish(floor, fixture::reading(12));
    CHECK(floor.begin(fixture::context).has_value());
}

TEST_CASE("The map rejects foreign observations and stale execution identifiers") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    auto other = fixture::reading();
    other.facts.map_id = "annex";
    fails_with(floor.observe(other, fixture::arrival, 500ms), MapFailure::WrongMap);
    CHECK(floor.observation("R6") == nullptr);
    fails_with(floor.set_access("R6", fixture::available()), MapFailure::UnknownRobot);
    auto move = driving(floor);
    SECTION("foreign environment") { move.issued.id.environment = revision; }
    SECTION("different order") { move.issued.id.order_id = "other"; }
    SECTION("shorter base") { move.issued.base_end = 0; }
    SECTION("rewritten base") { move.issued.edges = {"bc"}; }
    SECTION("unbounded extension") { move.issued.pending_extension = traffic::PendingExtension{"cmd", 2}; }
    fails_with(floor.record_move(move), MapFailure::WrongExecution);
    const auto work = review(floor);
    CHECK(work->inputs.traffic.executions.front().edges == std::vector<std::string>{"ab"});
}

TEST_CASE("An explicit end of execution and a later idle State are both required to retire the base") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    const auto move = driving(floor);
    review(floor);
    fails_with(floor.confirm_stop(move.issued.id), MapFailure::UnconfirmedStop);
    auto stopped = fixture::reading(11);
    stopped.facts.node_id = "B";
    stopped.facts.position.x = 4.;
    stopped.facts.order_id = move.issued.id.order_id;
    stopped.facts.order_update = move.order_update;
    stopped.facts.node_sequence = 2;
    publish(floor, stopped);
    REQUIRE(floor.confirm_stop(move.issued.id).has_value());
    CHECK(floor.state().reservations.robots.at("R6").route.has_value());
    const auto work = review(floor);
    CHECK(work->inputs.traffic.retired == std::vector<traffic::ExecutionId>{move.issued.id});
    const auto& record = floor.state().reservations.robots.at("R6");
    CHECK_FALSE(record.route);
    REQUIRE(record.occupancy);
    CHECK(record.occupancy->confirmed);
    CHECK(record.occupancy->stationary->position == traffic::Point{4., 0.});
    CHECK(work->inputs.traffic.robots.front().incoming_edge_id == "ab");
    ++stopped.stamp.header_id;
    publish(floor, stopped);
    const auto parked = review(floor);
    CHECK(parked->inputs.traffic.retired.empty());
    CHECK(parked->inputs.traffic.robots.front().incoming_edge_id == "ab");
    ++stopped.stamp.header_id;
    stopped.facts.order_id.clear();
    stopped.facts.order_update = stopped.facts.node_sequence = 0;
    publish(floor, stopped);
    CHECK_FALSE(review(floor)->inputs.traffic.robots.front().incoming_edge_id);
}

TEST_CASE("An idle message from another order or visit cannot retire the current execution") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    const auto move = driving(floor);
    review(floor);
    auto stopped = fixture::reading(11);
    stopped.facts.order_id = move.issued.id.order_id;
    stopped.facts.order_update = move.order_update;
    SECTION("other order") { stopped.facts.order_id = "old"; }
    SECTION("other update") { ++stopped.facts.order_update; }
    SECTION("beyond the issued base") { stopped.facts.node_sequence = 4; }
    SECTION("wrong node at visit one") { stopped.facts.node_sequence = 2; }
    publish(floor, stopped);
    fails_with(floor.confirm_stop(move.issued.id), MapFailure::UnconfirmedStop);
    CHECK(floor.state().reservations.robots.at("R6").route.has_value());
}

TEST_CASE("One stale robot cannot hide the expiry of a second observation during a calculation") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    auto stale = fixture::reading();
    stale.stamp.received_at -= 1s;
    publish(floor, stale);
    auto second = fixture::reading();
    second.robot.motion.robot_id = "R11";
    second.robot.assignment->robot_id = "R11";
    second.facts.node_id = "B";
    second.facts.position.x = 4.;
    publish(floor, second);
    const auto job = floor.begin(fixture::context).value();
    fails_with(floor.finish(job->assess({256}), 2401ms), MapFailure::UnverifiedProtection);
    CHECK_FALSE(floor.state().last_applied);
    CHECK(floor.needs_review());
}

TEST_CASE("A queue update cannot be lost while the worker is calculating") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    const auto first = floor.begin(fixture::context).value();
    snapshots::MissionQueue queue;
    queue.missions.emplace_back().mission_id = "replacement";
    queue.constraints.push_back({"replacement", "R6", "maintenance"});
    floor.set_queue(queue);
    fails_with(floor.finish(first->assess({256}), 2s), MapFailure::OutdatedResult);
    const auto fresh = review(floor);
    CHECK(fresh->inputs.assignments.missions.front().mission_id == "replacement");
    CHECK(fresh->inputs.assignments.pair_constraints.front().reason == "maintenance");
}

} // namespace fleet_control::planning::maps_test
