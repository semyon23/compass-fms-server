#include "SnapshotFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <array>

namespace fleet_control::planning::snapshots::test {
namespace {

auto build(const traffic::PlanningEnvironment& map, const RobotFrame& frame,
           const SnapshotContext& settings = context) {
    return build_snapshots(map, settings, std::span{&frame, 1});
}

TEST_CASE("One accepted observation supplies a stationary obstacle and a candidate at the same node") {
    const auto map = floor_map();
    ObservationHistory history{"R6", session};
    REQUIRE(history.accept(reading(), arrival, 500ms).has_value());
    const std::array robots{RobotFrame{*history.latest(), available()}};
    MissionQueue queue;
    auto& job = queue.missions.emplace_back();
    job.mission_id = "M";
    job.requirements.steps = {{"pickup", {{"B", {}}}, {}, {}}};
    const auto pair = build_snapshots(map, context, robots, queue);
    REQUIRE(pair.has_value());
    CHECK(pair->traffic.id == traffic::SnapshotId{map.id, 42});
    CHECK(pair->traffic.now == 2s);
    CHECK(pair->traffic.minimum_robot_gap_m == 0.25);
    CHECK(pair->assignments.calculation_time == arrival.wall);
    CHECK(pair->traffic.movements.empty());
    CHECK(pair->traffic.executions.empty());
    REQUIRE(pair->traffic.robots.size() == 1);
    const auto& stopped = pair->traffic.robots.front();
    REQUIRE(stopped.stationary);
    CHECK(stopped.stationary->observed_at == 1900ms);
    CHECK(stopped.stationary->sequence == 1);
    CHECK(stopped.stationary->max_age == 500ms);
    const auto batch = PlanningCoordinator{}.prepare_candidates(pair->assignments, pair->traffic.id, {});
    REQUIRE(batch.has_value());
    CHECK(batch->selection.candidates == std::vector<mission::Candidate>{{"M", "R6", "pickup", "B"}});

    auto next = reading(11);
    next.facts.node_id = "B";
    next.facts.position.x = 4.;
    REQUIRE(history.accept(next, arrival, 500ms).has_value());
    job.mission_id = "other";
    CHECK(stopped.node_id == "A");
    CHECK(pair->assignments.robots.front().start_node_id == "A");
    CHECK(pair->assignments.missions.front().mission_id == "M");
}

TEST_CASE("A fresh State from R11 cannot refresh R6 on the same map") {
    auto other_id = rt::identity;
    other_id.robot_id = "R11";
    other_id.serial_number = "111";
    auto sheet = rt::passport();
    sheet.header.serial_number = other_id.serial_number;
    const auto other = robot::read_profile(other_id, vda5050::json(sheet).dump()).value();
    const auto map = floor_map({profile().geometry, other.geometry});
    ObservationHistory r6{"R6", session};
    ObservationHistory r11{"R11", session};
    REQUIRE(r6.accept(reading(10), arrival, 500ms).value() == Change::Updated);
    auto cargo = rt::unloaded();
    cargo.robot_id = "R11";
    auto second = reading(10);
    second.robot = robot::prepare_robot(other, cargo).value();
    second.facts.node_id = "B";
    second.facts.position.x = 4.;
    second.stamp.received_at += 1s;
    auto later = context;
    later.clock = {arrival.wall + 1s, 3s};
    REQUIRE(r11.accept(second, later.clock, 500ms).value() == Change::Updated);
    const std::array robots{RobotFrame{*r6.latest(), available()}, RobotFrame{*r11.latest(), available()}};
    const auto pair = build_snapshots(map, later, robots).value();
    REQUIRE(pair.assignments.robots.size() == 2);
    REQUIRE(pair.traffic.robots.size() == 2);
    CHECK(pair.assignments.robots[0].availability == mission::Availability::Unavailable);
    CHECK(pair.assignments.robots[1].availability == mission::Availability::Ready);
    CHECK(pair.traffic.robots[0].stationary->observed_at == 1900ms);
    CHECK(pair.traffic.robots[1].stationary->observed_at == 2900ms);
}

TEST_CASE("Only a fresh, available, idle robot has a start node for assignment") {
    const auto map = floor_map();
    Observation seen{reading(), 1, 1900ms};
    RobotFrame frame{seen, available()};
    auto expected = mission::Availability::Unavailable;
    SECTION("too old") { seen.observed_at = 1499ms; }
    SECTION("charging") {
        seen.state.facts.charging = true;
        expected = mission::Availability::Charging;
    }
    SECTION("paused") { seen.state.facts.interrupted = true; }
    SECTION("Control has not confirmed access") {
        frame.access = {};
        expected = mission::Availability::Unknown;
    }
    SECTION("active action") {
        seen.state.facts.mission_id = "M";
        seen.state.facts.idle = false;
        seen.state.facts.operating = true;
        expected = mission::Availability::Busy;
    }
    SECTION("unknown load with bounded geometry") {
        auto unknown = rt::unloaded();
        unknown.loads.reset();
        seen.state.robot = robot::prepare_robot(profile(), unknown).value();
    }
    const auto pair = build(map, frame);
    REQUIRE(pair.has_value());
    const auto& candidate = pair->assignments.robots.front();
    CHECK(candidate.availability == expected);
    CHECK_FALSE(candidate.start_node_id);
    CHECK(candidate.allowed_mission_types.empty());
    CHECK(pair->traffic.robots.front().stationary.has_value());
}

TEST_CASE("The timeout boundary is inclusive and an old stationary obstacle retains its source time") {
    const auto map = floor_map();
    Observation seen{reading(), 2, 1500ms};
    RobotFrame frame{seen, available()};
    const auto fresh = build(map, frame).value();
    CHECK(fresh.assignments.robots.front().availability == mission::Availability::Ready);
    auto later = context;
    later.clock.elapsed += 1ms;
    const auto stale = build(map, frame, later).value();
    CHECK(stale.assignments.robots.front().unavailability_reason == "STALE_STATE");
    CHECK(stale.traffic.robots.front().stationary->observed_at == 1500ms);
}

TEST_CASE("An unconfirmed load change retains both contours and the lower speed limit") {
    const auto map = floor_map();
    Observation seen{reading(), 2, 1900ms};
    seen.state.robot = robot::prepare_robot(profile(), rt::loaded()).value();
    RobotFrame frame{seen, available()};
    frame.pending_loads = profile().geometry.possible_loads;
    frame.pending_speed_limit_mps = 0.8;
    frame.station_id = "dock";
    const auto pair = build(map, frame).value();
    const auto& robot = pair.traffic.robots.front();
    REQUIRE(robot.geometry->loads->size() == 1);
    CHECK(robot.geometry->pending_loads == frame.pending_loads);
    CHECK(robot.load_speed_limit_mps == 0.5);
    CHECK(robot.stationary->station_id == "dock");
    CHECK(pair.assignments.robots.front().availability == mission::Availability::Busy);
    CHECK(seen.state.robot.motion.geometry->pending_loads.empty());
}

TEST_CASE("A second visit to A is identified by sequence four on A-B-A-C") {
    const auto map = floor_map();
    Observation seen{reading(), 8, 1900ms};
    auto move = drive(seen);
    move.issued.edges = {"ab", "ba", "ac"};
    move.issued.base_end = 2;
    move.confirmed_visit = 2;
    move.waiting_for_release = true;
    seen.state.facts.node_sequence = 4;
    seen.state.facts.extension_requested = true;
    const auto pair = build(map, {seen, available(), move});
    REQUIRE(pair.has_value());
    CHECK(pair->assignments.robots.front().availability == mission::Availability::Busy);
    const auto& robot = pair->traffic.robots.front();
    CHECK_FALSE(robot.stationary);
    CHECK(robot.incoming_edge_id == "ba");
    REQUIRE(pair->traffic.executions.size() == 1);
    const auto& sample = *pair->traffic.executions.front().observation;
    CHECK(sample.sequence == 8);
    CHECK(sample.visit == 2);
    CHECK(sample.execution.revision == 7);
    CHECK(sample.status == traffic::MotionStatus::Ready);
    CHECK(sample.extension_requested);
    CHECK_FALSE(sample.speed_mps);
    CHECK_FALSE(move.issued.observation);
}

TEST_CASE("A confirmed turn inside the body keeps its actual pose and requires the right sequence") {
    const auto map = floor_map();
    Observation seen{reading(), 8, 1900ms};
    auto move = drive(seen);
    move.issued.position_tolerance_m.reset();
    move.issued.start_position_tolerance_m = .30;
    move.confirmed_visit = 1;
    auto& facts = seen.state.facts;
    facts.node_id = move.confirmed_node = "B";
    facts.node_sequence = 2;
    facts.position = {3.75, 0.};
    REQUIRE(confirms_boundary(map, seen.state, move));
    const auto pair = build(map, {seen, available(), move});
    REQUIRE(pair);
    const auto& sample = *pair->traffic.executions.front().observation;
    CHECK_FALSE(sample.edge_id);
    CHECK(sample.position == facts.position);
    CHECK(sample.heading_rad == seen.state.robot.motion.geometry->heading_rad);
    facts.node_sequence = 0;
    CHECK_FALSE(confirms_boundary(map, seen.state, move));
    facts.node_sequence = 2;
    facts.position.x = 3.;
    CHECK_FALSE(confirms_boundary(map, seen.state, move));
    CHECK_FALSE(build(map, {seen, available(), move}));
}

TEST_CASE("A remaining released edge alone does not prove departure from A") {
    const auto map = floor_map();
    Observation seen{reading(), 1, 1900ms};
    auto move = drive(seen);
    seen.state.facts.next_edge = ReleasedEdge{"ab", 1};
    const auto at_node = build(map, {seen, available(), move}).value();
    CHECK_FALSE(at_node.traffic.executions.front().observation->edge_id);
    seen.state.facts.position.x = 1.;
    ++seen.sequence;
    const auto stopped = build(map, {seen, available(), move}).value();
    CHECK(stopped.traffic.executions.front().observation->status == traffic::MotionStatus::Waiting);
    seen.state.facts.driving = true;
    ++seen.sequence;
    const auto on_edge = build(map, {seen, available(), move}).value();
    const auto& sample = *on_edge.traffic.executions.front().observation;
    CHECK(sample.edge_id == "ab");
    CHECK(sample.status == traffic::MotionStatus::Moving);
    const auto result = PlanningCoordinator{}.assess_traffic(map, on_edge.traffic, {}, {256});
    REQUIRE(result.has_value());
    REQUIRE(result->motion.size() == 1);
    CHECK(result->motion.front().issue == traffic::MotionIssue::None);
    CHECK(result->motion.front().edge_progress_m == 1.);
    CHECK(result->plans.empty());
}

TEST_CASE("An expired request cannot advance the base or clear the outstanding route") {
    const auto map = floor_map();
    Observation seen{reading(), 1, 1900ms};
    const auto move = drive(seen);
    seen.state.facts.extension_requested = true;
    const auto pair = build(map, {seen, available(), move}).value();
    const auto fresh = PlanningCoordinator{}.assess_traffic(map, pair.traffic, {}, {256}).value();
    traffic::PlanningState prior;
    prior.last_applied = fresh.source;
    prior.reservations = fresh.reservations;
    prior.observations.emplace("R6", fresh.motion.front().accepted.value());
    auto later = context;
    ++later.sequence;
    later.clock.elapsed += 1s;
    later.clock.wall += 1s;
    const auto expired = build(map, {seen, available(), move}, later).value();
    const auto result = PlanningCoordinator{}.assess_traffic(map, expired.traffic, prior, {256});
    REQUIRE(result.has_value());
    REQUIRE(result->motion.size() == 1);
    CHECK(result->motion.front().issue == traffic::MotionIssue::StaleObservation);
    CHECK_FALSE(result->motion.front().accepted);
    CHECK(result->plans.empty());
    CHECK_FALSE(result->reservations.robots.at("R6").committed.empty());
}

TEST_CASE("An interrupted robot never forwards a base request as actionable") {
    const auto map = floor_map();
    Observation seen{reading(), 1, 1900ms};
    const auto move = drive(seen);
    seen.state.facts.interrupted = true;
    seen.state.facts.extension_requested = true;
    const auto pair = build(map, {seen, available(), move}).value();
    const auto& sample = *pair.traffic.executions.front().observation;
    CHECK(sample.status == traffic::MotionStatus::Interrupted);
    CHECK_FALSE(sample.extension_requested);
}

TEST_CASE("A base request must match the issued execution and exact visit") {
    const auto map = floor_map();
    Observation seen{reading(), 2, 1900ms};
    auto move = drive(seen);
    auto& facts = seen.state.facts;
    facts.extension_requested = true;
    auto expected = Issue::WrongExecution;
    SECTION("mission") { facts.mission_id = "other"; }
    SECTION("order") { facts.order_id = "previous"; }
    SECTION("VDA update is not the route revision") { facts.order_update = 7; }
    SECTION("environment") { ++move.issued.id.environment.revision; }
    SECTION("idle before the end") { facts.idle = true; }
    SECTION("same node at another visit") { facts.node_sequence = 4; expected = Issue::WrongVisit; }
    SECTION("odd sequence") { facts.node_sequence = 1; expected = Issue::WrongVisit; }
    SECTION("reported node outside base") {
        move.issued.base_end = 0;
        move.confirmed_visit = 1;
        move.confirmed_node = facts.node_id = "B";
        facts.node_sequence = 2;
        expected = Issue::OutsideBase;
    }
    SECTION("edge past the released boundary") {
        move.issued.base_end = 0;
        facts.next_edge = ReleasedEdge{"ab", 1};
        expected = Issue::OutsideBase;
    }
    SECTION("wrong edge") { facts.next_edge = ReleasedEdge{"ac", 1}; expected = Issue::WrongEdge; }
    SECTION("wrong edge sequence") { facts.next_edge = ReleasedEdge{"ab", 3}; expected = Issue::WrongEdge; }
    SECTION("off the node without a confirmed edge") { facts.position.x = 1.; expected = Issue::WrongEdge; }
    const auto pair = build(map, {seen, available(), move});
    REQUIRE_FALSE(pair.has_value());
    CHECK(pair.error().issue == expected);
    CHECK(pair.error().robot_id == "R6");
}

TEST_CASE("Start radius accepts the measured pose only inside the confirmed node") {
    const auto map = floor_map();
    Observation seen{reading(), 1, 1900ms};
    auto settings = context;
    settings.start_position_tolerance_m = .30;
    auto& facts = seen.state.facts;
    facts.position = {.30, 0.};
    const auto accepted = build(map, {seen, available()}, settings);
    REQUIRE(accepted);
    REQUIRE(accepted->traffic.robots.front().stationary);
    CHECK(accepted->traffic.robots.front().stationary->position == facts.position);
    facts.position.y = .001;
    const auto outside = build(map, {seen, available()}, settings);
    REQUIRE_FALSE(outside);
    CHECK(outside.error().issue == Issue::UnverifiedStop);
    facts.position = {4., 0.}; // Точно на B, но State подтверждает A.
    CHECK_FALSE(build(map, {seen, available()}, settings));
}

TEST_CASE("Unconfirmed movement cannot turn into a stationary start") {
    const auto map = floor_map();
    Observation seen{reading(), 1, 1900ms};
    auto& facts = seen.state.facts;
    SECTION("driving") { facts.driving = true; }
    SECTION("rotating") { facts.angular_speed = -0.1; }
    SECTION("speed despite idle") { facts.speed_mps = 0.1; }
    SECTION("an outstanding order") { facts.idle = false; }
    SECTION("working at a node with an unconfirmed horizon") {
        facts.idle = false;
        facts.operating = true;
        facts.mission_id = "M";
        facts.route_pending = true;
    }
    SECTION("outside tolerance") { facts.position.x = 0.2; }
    SECTION("remaining edge") { facts.next_edge = ReleasedEdge{"ab", 1}; }
    const auto result = build(map, {seen, available()});
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().issue == Issue::UnverifiedStop);
}

TEST_CASE("A contradictory frame rejects both snapshots together") {
    const auto map = floor_map();
    Observation seen{reading(), 1, 1900ms};
    RobotFrame frame{seen, available()};
    auto expected = Issue::InvalidTime;
    SECTION("different map") { seen.state.facts.map_id = "annex"; expected = Issue::WrongMap; }
    SECTION("unknown node") { seen.state.facts.node_id = "removed"; expected = Issue::UnknownNode; }
    SECTION("future observation") { seen.observed_at = 2001ms; }
    SECTION("missing sequence") { seen.sequence = 0; }
    SECTION("different profile") {
        seen.state.robot.motion.geometry->profile_id = "new";
        expected = Issue::WrongProfile;
    }
    SECTION("another Dispatch") {
        seen.state.stamp.session.dispatch_instance = "other";
        expected = Issue::WrongSession;
    }
    SECTION("duplicate robot") {
        const std::array both{frame, frame};
        const auto result = build_snapshots(map, context, both);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().issue == Issue::DuplicateRobot);
        return;
    }
    const auto pair = build(map, frame);
    REQUIRE_FALSE(pair.has_value());
    CHECK(pair.error().issue == expected);
}

} // namespace
} // namespace fleet_control::planning::snapshots::test
