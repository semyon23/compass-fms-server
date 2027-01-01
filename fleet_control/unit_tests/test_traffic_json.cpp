#include "api/TrafficResources.hpp"
#include "api/ServiceJson.hpp"
#include "unit_tests/MissionFixture.hpp"
#include "planning/tests/MapFixture.hpp"

#include <google/protobuf/util/time_util.h>

namespace fleet_control::planning::maps_test {
namespace {

api::TrafficSnapshot sample() {
    api::TrafficSnapshot result{"control-1", 42, "map-2", fixture::arrival, 500ms, {}, {}};
    auto definition = roads();
    definition.edges.push_back({"ba", "B", "A", {}, 1.});
    result.frame.environment = std::make_shared<const traffic::PlanningEnvironment>(prepare(original, definition));
    result.frame.state = std::make_shared<const traffic::PlanningState>();
    result.frame.complete = true;
    const auto stamp = fixture::reading().stamp;
    result.frame.samples.emplace("R6", stamp);
    auto& roster = result.roster;
    roster.complete = true;
    roster.dispatch_instance = stamp.session.dispatch_instance;
    auto& member = roster.members["R6"];
    member.registration = "reg-6";
    member.assigned_map = "floor";
    member.linked = member.synchronized = true;
    auto& status = member.status.emplace();
    status.set_registration_id(member.registration);
    status.set_robot_id("R6");
    status.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
    status.set_localized(true);
    status.mutable_pose()->set_map_id("floor");
    *status.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(
        stamp.received_at.time_since_epoch().count());
    auto* sample = status.mutable_observed_order()->mutable_sample();
    sample->set_header_id(stamp.header_id);
    sample->set_observation_epoch(stamp.session.observation_epoch);
    return result;
}

api::TrafficSnapshot charging_site() {
    auto snapshot = sample();
    auto graph = roads();
    graph.stations.front().kind = traffic::StationKind::Charging;
    snapshot.frame.environment = std::make_shared<const traffic::PlanningEnvironment>(prepare(original, graph));
    snapshot.services.reconciled = true;
    snapshot.visits_complete = true;
    return snapshot;
}

TEST_CASE("An unclaimed service place is free only in a reconciled snapshot") {
    auto snapshot = charging_site();
    const auto place = [&] { return api::station_summary(snapshot, true).at(0).at("servicePlace"); };
    CHECK(place().at("state") == "FREE");
    snapshot.services.protected_nodes.insert("A");
    CHECK(place().at("state") == "UNKNOWN");
    CHECK(place().at("protected") == true);
    snapshot.services.protected_nodes.clear();
    snapshot.services.reconciled = false;
    CHECK(place().at("state") == "UNKNOWN");
    CHECK(place().at("protected").is_null());
}

TEST_CASE("Only a current evaluation can report waiting robots and checked approaches") {
    auto snapshot = charging_site();
    auto& board = snapshot.services;
    board.waiting_current = true;
    board.waiting.emplace("R6", service::ServiceWait{service::Reason::WaitingForSpace,
        mission_planning_core::MissionType::Charging, snapshot.frame.samples.at("R6").session});
    board.evaluated[{"dock", "A"}].insert("R6");
    const auto queue = [&] { return api::automation_json(snapshot, true); };
    const auto approaches = [&] { return api::place_json(snapshot, "dock", true).at("approaches"); };
    CHECK(queue().at("queueState") == "UNORDERED");
    CHECK(queue().at("waiting").at(0).at("reasonCode") == "WAITING_FOR_SPACE");
    CHECK(approaches().at(0).at("evaluatedRobotIds").at(0) == "R6");
    board.partial = true;
    CHECK(queue().at("queueState") == "PARTIAL");
    board.waiting_current = false;
    CHECK(queue().at("queueState") == "UNKNOWN");
    CHECK(queue().at("waiting").empty());
    CHECK(approaches().at(0).at("evaluatedRobotIds").empty());
}

TEST_CASE("Telemetry, service completion and departure are independent facts") {
    auto snapshot = charging_site();
    auto job = mission_fixture::request();
    job.requested_robot_id = "R6";
    job.trace.registration = "reg-6";
    job.trace.map_instance = "map-2";
    job.steps.front().node_id = "dock";
    job.service = ServiceOrder{ServiceKind::Charging, "A", {}, 7};
    job.state = "COMPLETED";
    snapshot.services.places.emplace("dock", service::ClaimStatus{job, service::PlaceState::Occupied, false, true});
    auto& live = *snapshot.roster.members.at("R6").status;
    live.mutable_power()->set_charging(true);
    live.mutable_power()->set_state_of_charge(91.);
    auto* stop = live.mutable_charging_stop();
    stop->set_action_id("stop-42");
    stop->set_mission_id(job.id);
    stop->set_result(fms::v1::ACTION_STATUS_FINISHED);
    *stop->mutable_observed_at() = live.last_state_at();
    const auto place = [&] { return api::place_json(snapshot, "dock", true); };
    CHECK(place().at("owner").at("phase") == "CHARGING");
    CHECK(place().at("owner").at("stopCharging").at("result") == "FINISHED");
    stop->set_mission_id("another");
    CHECK(place().at("owner").at("stopCharging").at("result").is_null());
    live.mutable_power()->set_charging(false);
    CHECK(place().at("owner").at("phase") == "CHARGING_ENDED");
    CHECK(place().at("state") == "OCCUPIED");
    snapshot.services.places.at("dock").leaving = true;
    CHECK(place().at("owner").at("phase") == "DEPARTING");
    snapshot.roster.members.at("R6").registration = "replacement";
    CHECK(place().at("state") == "UNKNOWN");
    CHECK(place().at("owner").is_null());
    CHECK(place().at("protected") == true);
}

TEST_CASE("Repeated traffic reads expire the charging flag without losing the last battery reading") {
    auto snapshot = charging_site();
    auto* power = snapshot.roster.members.at("R6").status->mutable_power();
    power->set_state_of_charge(0.);
    power->set_charging(true);
    const auto participant = [&] { return api::traffic_json(snapshot).at("participants").at(0); };
    CHECK(participant().at("chargingNow") == true);
    snapshot.captured.wall += 501ms;
    CHECK(participant().at("chargingNow").is_null());
    CHECK(participant().at("stateOfCharge") == 0.);
}

TEST_CASE("Station visits distinguish repeated stops, unknown equipment and a replaced robot") {
    auto snapshot = sample();
    auto job = mission_fixture::request();
    job.state = "ASSIGNED";
    job.robot_id = "R6";
    job.trace.registration = "reg-6";
    job.trace.map_instance = "map-2";
    job.trace.map_version = 7;
    job.trace.attempt_id = "m1/1";
    job.steps[0].node_id = job.steps[1].node_id = "dock";
    job.trace.assignment = {{"arrivalNodeId", "A"}};
    const Mission* jobs[]{&job};
    api::collect_visits(snapshot, jobs, true);
    const auto station = api::traffic_json(snapshot).at("stations").at(0);
    CHECK(station.at("occupancy").at("state") == "UNKNOWN");
    CHECK(station.at("equipment").at("state") == "UNKNOWN");
    CHECK(station.at("queue").at("state") == "UNDETERMINED");
    const auto& visits = station.at("visits");
    REQUIRE(visits.size() == 2);
    CHECK(visits.at(0).at("visitId") != visits.at(1).at("visitId"));
    CHECK(visits.at(0).at("arrivalNodeId") == "A");
    CHECK(visits.at(1).at("arrivalNodeId").is_null());
    job.trace.registration = "former";
    api::collect_visits(snapshot, jobs, true);
    CHECK_FALSE(snapshot.visits_complete);
    CHECK(snapshot.visits.empty());
    api::collect_visits(snapshot, {}, false);
    CHECK(api::station_summary(snapshot, true).at(0).at("queue").at("state") == "UNKNOWN");
    api::collect_visits(snapshot, {}, true);
    CHECK(api::station_summary(snapshot, true).at(0).at("queue").at("state") == "EMPTY");
}

TEST_CASE("Station visits do not depend on the mission list page size") {
    auto snapshot = sample();
    std::vector<Mission> jobs;
    for (int i = 0; i < 201; ++i) {
        auto& job = jobs.emplace_back(mission_fixture::request(std::to_string(i)));
        job.robot_id = "R" + job.id;
        job.state = "ASSIGNED";
        job.trace.registration = "registration-" + job.id;
        job.trace.map_instance = snapshot.map_instance;
        job.trace.map_version = 7;
        job.trace.attempt_id = job.id + "/1";
        job.steps.front().node_id = "dock";
        auto& member = snapshot.roster.members[job.robot_id];
        member.linked = true;
        member.registration = job.trace.registration;
    }
    std::vector<const Mission*> active;
    for (const auto& job : jobs) active.push_back(&job);
    api::collect_visits(snapshot, active, true);
    CHECK(snapshot.visits.at("dock").size() == jobs.size());
}

TEST_CASE("Traffic keeps each occurrence of a repeated node and separates the pending base") {
    auto snapshot = sample();
    auto& route = snapshot.frame.status.routes.emplace_back();
    route.robot_id = "R6";
    route.mission_id = "M";
    auto& trip = snapshot.frame.journeys["R6"];
    trip.mission = "M";
    trip.confirmed.emplace();
    auto& move = *trip.confirmed;
    move.issued.id = {original, "R6", "M-s0", "s0", 0};
    move.issued.origin = "A";
    move.issued.edges = {"ab", "ba", "ab", "bc"};
    move.issued.base_end = 2;
    move.issued.issued_speed_limits_mps = {0.6, 0.6};
    move.confirmed_visit = 2;
    move.confirmed_node = "A";
    auto draft = std::make_shared<dispatch::Command>();
    draft->next = move.issued;
    draft->next.base_end = 3;
    draft->next.issued_speed_limits_mps.emplace_back(0.3);
    draft->order_update = 1;
    trip.pending = std::make_shared<const dispatch::Reservation>(dispatch::Reservation{draft, "extension", {original, 7}});
    trip.unknown = true;
    CHECK(api::traffic_json(snapshot).at("routes").at(0).at("assignmentAttemptId").is_null());
    snapshot.attempts.emplace("M", "M/2");
    const auto response = api::traffic_json(snapshot);
    const auto& item = response.at("routes").at(0);
    CHECK(item.at("assignmentAttemptId") == "M/2");
    CHECK(item.at("visits").at(0).at("nodeId") == "A");
    CHECK(item.at("visits").at(2).at("nodeId") == "A");
    CHECK(item.at("confirmedEnd").at("sequenceId") == 4);
    CHECK(item.at("pendingEnd").at("sequenceId") == 6);
    CHECK(item.at("command").at("outcome") == "UNKNOWN");
    CHECK(item.at("issuedLimitsMps").size() == 2);
    CHECK(item.at("pendingLimitsMps").size() == 1);
    CHECK(item.at("remainingBaseM").is_null());
    CHECK(response.at("validUntil") == "1970-01-01T00:00:21.400Z");
    snapshot.roster.members.at("R6").linked = false;
    CHECK(api::traffic_json(snapshot).at("routes").empty());
}

TEST_CASE("A later review does not change the measured issue or hide simultaneous triggers") {
    auto snapshot = sample();
    auto& journey = snapshot.frame.journeys["R6"];
    journey.mission = "M";
    journey.history.review = movement::ReviewRecord{
        1990ms, traffic::BaseReview{1., 1.5, true, true}, traffic::Decision::Keep};
    journey.history.issue = movement::IssueRecord{
        "cmd", "M-s0", 8, 1600ms, 1700ms, 3.9, 6.9, 1, 2, traffic::CommandOutcome::Accepted};
    const auto response = api::traffic_json(snapshot);
    const auto& item = response.at("decisions").at(0);
    CHECK(item.at("lastReview").at("reasons").size() == 3);
    CHECK(item.at("lastReview").at("result") == "KEEP");
    CHECK(item.at("lastIssue").at("outcome") == "ACCEPTED");
    CHECK(item.at("lastIssue").at("beforeM") == 3.9);
    CHECK(item.at("lastIssue").at("afterM") == 6.9);
    CHECK(item.at("lastIssue").at("beforeEndSequenceId") == 2);
    CHECK(item.at("lastIssue").at("afterEndSequenceId") == 4);
}

TEST_CASE("Only the forecast at the exact confirmed visit measures remaining base") {
    traffic::ExecutionState issued;
    issued.id = {original, "R6", "M-s0", "s0", 1};
    issued.base_end = 2;
    traffic::MotionAssessment motion;
    motion.execution = issued.id;
    motion.accepted.emplace();
    motion.accepted->execution = issued.id;
    motion.remaining_m = 10.;
    motion.visits = {{0, "A", 0.}, {1, "B", 2.}, {2, "A", 4.}, {3, "C", 10.}};
    CHECK(movement::remaining_base(motion, issued) == 4.);
    ++issued.id.revision;
    CHECK_FALSE(movement::remaining_base(motion, issued));
}

TEST_CASE("Protection preserves unknown ends and does not change ownership after registration replacement") {
    auto snapshot = sample();
    auto state = std::make_shared<traffic::PlanningState>();
    auto& robot = state->reservations.robots["R6"];
    robot.unbounded = false;
    traffic::ReservationSpace point{1, {}, {traffic::NodeUse{"B"}}};
    robot.occupancy = traffic::Occupancy{point, 1900ms, true};
    robot.committed.push_back({point, {}});
    robot.committed.push_back({point, "cmd"});
    robot.planned.push_back({point, traffic::TimeWindow{2400ms, 2500ms}});
    state->returns.push_back({"R6", 1, {}});
    snapshot.frame.state = state;
    auto items = api::reservations_json(snapshot);
    REQUIRE(items.size() == 5);
    CHECK(items.at(0).at("kind") == "OCCUPIED");
    CHECK(items.at(1).at("kind") == "COMMITTED");
    CHECK(items.at(1).at("validTo").is_null());
    CHECK(items.at(2).at("kind") == "PENDING");
    CHECK(items.at(2).at("commandId") == "cmd");
    CHECK(items.at(3).at("kind") == "FORECAST");
    CHECK_FALSE(items.at(3).at("validTo").is_null());
    CHECK(items.at(4).at("kind") == "REQUIRED_EXIT");
    ++snapshot.revision;
    CHECK(items == api::reservations_json(snapshot));
    snapshot.roster.members.at("R6").linked = false;
    for (const auto& item : api::reservations_json(snapshot)) CHECK(item.at("ownerRegistrationId").is_null());
}

} // namespace
} // namespace fleet_control::planning::maps_test
