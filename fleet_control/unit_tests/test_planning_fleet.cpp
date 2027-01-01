#include "fleet/PlanningFleet.hpp"
#include "api/TrafficResources.hpp"
#include "fleet/Availability.hpp"
#include "fleet/RobotMapPolicy.hpp"
#include "planning/tests/MapFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <google/protobuf/util/time_util.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <string>
#include <vector>

namespace fleet_control::planning::fleet_test {
namespace {

namespace db = fms::database::v1;
namespace fixture = snapshots::test;
namespace rt = robot::test;
using namespace std::chrono_literals;
using google::protobuf::util::TimeUtil;
using maps_test::fails_with;

nlohmann::json document() {
    return nlohmann::json::parse(R"({
        "width": 40, "height": 20, "meta": {"resolution": 1, "origin": [-2,-2]},
        "waypoints": [{"id":"A", "u":2, "v":18}, {"id":"B", "u":6, "v":18}],
        "edges": [{"id":"ab", "from":"A", "to":"B", "maxSpeed":1}],
        "zones": [{"id":"slow","type":"SPEED_LIMIT","maximumSpeed":0.4,
                   "vertices":[{"u":3,"v":17},{"u":5,"v":17},{"u":5,"v":19},{"u":3,"v":19}]}]
    })");
}

db::RobotSpec spec() {
    db::RobotSpec value;
    value.set_robot_id("R6");
    value.set_assigned_map_id("floor");
    value.set_manufacturer(rt::identity.manufacturer);
    value.set_serial_number(rt::identity.serial_number);
    value.set_lifecycle(db::ROBOT_LIFECYCLE_ACTIVE);
    value.mutable_created_at()->set_seconds(1);
    return value;
}

fms::v1::RobotStatus state(std::uint32_t header = 10, std::int64_t passport_ms = 12345) {
    fms::v1::RobotStatus status;
    status.set_robot_id("R6");
    status.set_localized(true);
    status.set_connection(fms::v1::CONNECTION_STATE_ONLINE);
    status.set_operating_mode(fms::v1::OPERATING_MODE_AUTOMATIC);
    status.mutable_safety()->set_emergency_stop(fms::v1::EMERGENCY_STOP_NONE);
    status.set_loads_observed(true);
    status.mutable_power()->set_state_of_charge(70.);
    status.mutable_pose()->set_map_id("floor");
    status.set_last_node_id("A");
    *status.mutable_last_state_at() = TimeUtil::MillisecondsToTimestamp(20900);
    *status.mutable_factsheet_received_at() = TimeUtil::MillisecondsToTimestamp(passport_ms);
    auto* order = status.mutable_observed_order();
    order->set_idle(true);
    auto* sample = order->mutable_sample();
    sample->set_observation_epoch(fixture::session.observation_epoch);
    sample->set_header_id(header);
    *sample->mutable_factsheet_received_at() = status.factsheet_received_at();
    return status;
}

struct Inputs {
    PlanningRegistry registry;
    std::vector<std::string> warnings;
    std::vector<ProfileRequest> requests;
    snapshots::ClockSample now{fixture::arrival};
    PlanningMaps::Report report = [this](const auto&, const auto& issue) { warnings.push_back(issue); };
    PlanningMaps maps{registry, report};
    PlanningFleet fleet{maps, fixture::context.state_timeout, [this] { return now; },
                         [this](ProfileRequest request) { requests.push_back(std::move(request)); }, report};

    Inputs() {
        fleet.open_stream(fixture::session.dispatch_instance);
        fleet.registry_ready(true);
    }

    void load() {
        maps.save("floor", 7, document());
        fleet.map_loaded("floor");
    }

    void idle() {
        db::RobotAvailability value;
        value.set_state(db::AVAILABILITY_STATE_IDLE);
        fleet.availability("R6", value);
    }

    void reply(std::size_t n, const vda5050::Factsheet& passport = rt::passport()) {
        const auto request = requests.at(n);
        auto identity = rt::identity;
        identity.factsheet_at = request.revision;
        fleet.profile_received(request, robot::read_profile(identity, vda5050::json(passport).dump()));
    }

    MapPlanningContext& ready() {
        load();
        fleet.registered(spec());
        fleet.status(state());
        idle();
        reply(0);
        auto* map = registry.find("floor");
        REQUIRE(map);
        REQUIRE(map->inputs_available());
        REQUIRE(map->observation("R6"));
        return *map;
    }
};

TEST_CASE("Cold start collects geometry before the first State enters the recovery session") {
    Inputs in;
    in.load();
    auto& map = *in.registry.find("floor");
    map.require_inventory(true);
    int submitted = 0;
    in.fleet.submit = [&](snapshots::LiveState sample, PlanningFleet::Applied done) {
        ++submitted;
        REQUIRE(sample.stamp.header_id == 10);
        done(map, "R6", map.observe(std::move(sample), in.now, fixture::context.state_timeout));
        return true;
    };
    in.fleet.on_sample = [](auto& owner, const auto&) { CHECK(owner.recovering("R6")); };
    in.fleet.registered(spec());
    in.fleet.status(state());
    in.reply(0);
    REQUIRE(submitted == 0);
    REQUIRE(map.inputs_available());
    REQUIRE_FALSE(map.observation("R6"));
    const auto roster = in.fleet.roster("floor");
    const auto tickets = map.restart(fixture::session.dispatch_instance, roster, in.now.elapsed).value();
    REQUIRE_FALSE(tickets.at("R6")->previous);
    in.fleet.map_loaded("floor");
    CHECK(submitted == 1);
    CHECK(map.recovering("R6"));
}

TEST_CASE("A late map callback cannot restore readiness after the robot stream closes") {
    Inputs in;
    auto& map = in.ready();
    PlanningFleet::Applied reply;
    in.fleet.submit = [&](snapshots::LiveState, PlanningFleet::Applied applied) {
        reply = std::move(applied);
        return true;
    };
    in.fleet.status(state(11));
    REQUIRE(reply);
    in.fleet.open_stream({});
    reply(map, "R6", MapResult<snapshots::Change>{snapshots::Change::Updated});
    CHECK_FALSE(map.inputs_available());
}

TEST_CASE("Recovery receives the original reading while the robot is unavailable for new work") {
    Inputs in;
    auto& map = in.ready();
    REQUIRE(in.fleet.profile("R6"));
    CHECK(in.fleet.roster("floor") == std::vector<std::string>{"R6"});
    CHECK(in.fleet.roster("elsewhere").empty());
    map.interrupt("R6", fixture::session.dispatch_instance, in.now.elapsed, recovery::Cause::Recheck).value();
    unsigned received{};
    in.fleet.on_sample = [&](auto& owner, const snapshots::LiveState& sample) {
        CHECK(&owner == &map);
        CHECK(sample.stamp.header_id == 11);
        ++received;
    };
    in.fleet.status(state(11));
    CHECK(received == 1);
    CHECK(map.inputs_available());
    CHECK(map.recovering("R6"));
}

TEST_CASE("A registration, matching live State and passport form one map input regardless of arrival order") {
    Inputs in;
    SECTION("State before registry and map") {
        in.fleet.status(state());
        CHECK(in.requests.empty());
        in.fleet.registered(spec());
        in.reply(0);
        in.load();
    }
    SECTION("map before registry and State") {
        in.load();
        in.fleet.registered(spec());
        REQUIRE(in.requests.empty());
        CHECK_FALSE(in.registry.find("floor")->inputs_available());
        in.fleet.status(state());
        in.reply(0);
    }
    in.idle();
    auto& owner = *in.registry.find("floor");
    REQUIRE(owner.inputs_available());
    CHECK(owner.environment().id.map_version == 7);
    REQUIRE(owner.environment().profiles().contains(fixture::profile().geometry.id));
    CHECK(owner.environment().network().edges.at("ab").zone_speed_limit == 0.4);
    const auto work = owner.begin(fixture::context).value();
    REQUIRE(work->inputs.assignments.robots.size() == 1);
    CHECK(work->inputs.assignments.robots.front().availability == mission_planning_core::Availability::Ready);
    CHECK(work->inputs.traffic.robots.front().node_id == "A");
    CHECK_FALSE(owner.command_offers());
    CHECK(in.warnings.empty());
}

TEST_CASE("One pending lookup uses the newest State and late headers cannot move the robot back") {
    Inputs in;
    in.load();
    in.fleet.registered(spec());
    in.fleet.status(state());
    auto newer = state(11);
    newer.set_last_node_id("B");
    newer.mutable_pose()->set_x(4.);
    in.fleet.status(newer);
    in.fleet.status(state(9));
    REQUIRE(in.requests.size() == 1);
    in.reply(0);
    auto& map = *in.registry.find("floor");
    REQUIRE(map.observation("R6"));
    const auto revision = map.input_revision();
    in.fleet.status(state(10));
    in.fleet.status(newer);
    in.fleet.registered(spec());
    CHECK(map.observation("R6")->state.facts.node_id == "B");
    CHECK(map.observation("R6")->sequence == 1);
    CHECK(map.input_revision() == revision);
    CHECK(in.requests.size() == 1);
}

TEST_CASE("A new passport fences the running calculation until the matching State arrives") {
    Inputs in;
    auto& map = in.ready();
    const auto first = maps_test::review(map);
    const auto prior = map.state();
    const auto running = map.begin(fixture::context).value();
    auto announcement = state(10);
    *announcement.mutable_factsheet_received_at() = TimeUtil::MillisecondsToTimestamp(13000);
    in.fleet.status(announcement);
    REQUIRE_FALSE(map.inputs_available());
    in.reply(1);
    CHECK_FALSE(map.inputs_available());
    fails_with(map.finish(running->assess({256}), 2s), MapFailure::OutdatedResult);
    fails_with(map.begin(fixture::context), MapFailure::IncompleteInputs);
    CHECK(map.state() == prior);
    in.fleet.status(state(11, 13000));
    REQUIRE(map.inputs_available());
    REQUIRE(map.has_replacement());
    CHECK(map.environment().id == first->id().environment);
    const auto replacement = map.begin_replacement(fixture::context).value();
    CHECK(replacement->id().environment.revision > first->id().environment.revision);
    REQUIRE(map.finish(replacement->assess({256}), 2s).has_value());
    CHECK(map.environment().profiles().contains("R6/13000"));
    CHECK_FALSE(map.current(first->id()));
}

TEST_CASE("An older profile response cannot override a newer request or revive a deleted registration") {
    Inputs in;
    in.load();
    in.fleet.registered(spec());
    in.fleet.status(state());
    auto& map = *in.registry.find("floor");
    SECTION("passport changed") {
        in.fleet.status(state(11, 13000));
        REQUIRE(in.requests.size() == 2);
        in.reply(0);
        CHECK_FALSE(map.inputs_available());
        CHECK_FALSE(map.observation("R6"));
        in.reply(1);
        CHECK(map.inputs_available());
        CHECK(map.environment().profiles().contains("R6/13000"));
    }
    SECTION("excluded by registration") {
        auto deleting = spec();
        deleting.set_lifecycle(db::ROBOT_LIFECYCLE_PENDING_DELETE);
        in.fleet.registered(deleting);
        in.reply(0);
        CHECK_FALSE(map.inputs_available());
        CHECK_FALSE(map.observation("R6"));
    }
    SECTION("new registration under the same ID") {
        auto next = spec();
        next.mutable_created_at()->set_seconds(2);
        in.fleet.registered(next);
        in.reply(0);
        CHECK_FALSE(map.inputs_available());
        CHECK_FALSE(map.observation("R6"));
        in.fleet.status(state(11));
        in.reply(1);
        CHECK(map.inputs_available());
    }
}

TEST_CASE("A replacement robot cannot take over a previous observation with the same ID") {
    Inputs in;
    auto& map = in.ready();
    maps_test::review(map);
    const auto prior = map.state();
    auto replacement = spec();
    replacement.mutable_created_at()->set_seconds(2);
    in.fleet.registered(replacement);
    in.fleet.status(state(11));
    in.fleet.registered(replacement);
    REQUIRE_FALSE(map.inputs_available());
    CHECK(map.state() == prior);
    CHECK(in.requests.size() == 1);
    CHECK_FALSE(in.warnings.empty());
}

TEST_CASE("A failed profile lookup retries on registry sync without one RPC per State") {
    Inputs in;
    in.load();
    in.fleet.registered(spec());
    in.fleet.status(state());
    in.fleet.profile_received(in.requests.at(0), std::unexpected(robot::RobotIssue{
        robot::RobotError::RegistryUnavailable, "R6", "GetFactsheet"}));
    in.fleet.status(state(11));
    REQUIRE(in.requests.size() == 1);
    REQUIRE_FALSE(in.registry.find("floor")->inputs_available());
    in.fleet.registered(spec());
    REQUIRE(in.requests.size() == 2);
    in.reply(1);
    CHECK(in.registry.find("floor")->inputs_available());
}

TEST_CASE("Live load dimensions and mounting override the matching passport envelope") {
    Inputs in;
    in.load();
    in.fleet.registered(spec());
    auto loaded = state();
    auto* load = loaded.add_loads();
    load->set_load_id("1");
    load->set_load_type("EPAL");
    load->set_position("front");
    auto passport = rt::passport();
    double length = 1.2;
    SECTION("only the passport carries dimensions and mounting") {}
    SECTION("State carries both") {
        length = 1.6;
        load->mutable_dimensions()->set_length_m(length);
        load->mutable_dimensions()->set_width_m(0.9);
        load->mutable_reference()->set_theta_rad(0.);
    }
    SECTION("neither source bounds the cargo") {
        auto& rule = passport.load_specification.load_sets->front();
        rule.load_dimensions.reset();
        rule.bounding_box_reference.reset();
        length = 0.;
    }
    in.fleet.status(loaded);
    in.reply(0, passport);
    auto& owner = *in.registry.find("floor");
    if (length == 0.) {
        CHECK_FALSE(owner.inputs_available());
        CHECK_FALSE(owner.observation("R6"));
        CHECK_FALSE(in.warnings.empty());
        return;
    }
    REQUIRE(owner.inputs_available());
    const auto work = owner.begin(fixture::context).value();
    const auto& robot = work->inputs.traffic.robots.front();
    REQUIRE(robot.geometry->loads);
    REQUIRE(robot.geometry->loads->size() == 1);
    CHECK(robot.geometry->loads->front().contour.at(1).x == length / 2.);
    CHECK(robot.load_speed_limit_mps == 0.5);
}

TEST_CASE("A missing observation of the load protects its envelope without enabling assignment") {
    Inputs in;
    auto& map = in.ready();
    auto unknown = state(11);
    unknown.set_loads_observed(false);
    in.fleet.status(unknown);
    REQUIRE(map.inputs_available());
    const auto work = map.begin(fixture::context).value();
    REQUIRE(work->inputs.traffic.robots.front().geometry);
    CHECK_FALSE(work->inputs.traffic.robots.front().geometry->loads);
    CHECK(work->inputs.assignments.robots.front().unavailability_reason == "UNKNOWN_LOAD");
}

TEST_CASE("Unusable robot data hold the affected map and preserve existing reservations") {
    Inputs in;
    auto& map = in.ready();
    in.maps.save("annex", 1, document());
    const auto old = maps_test::review(map);
    const auto prior = map.state();
    SECTION("unknown load type and no dimensions") {
        auto bad = state(11);
        bad.add_loads()->set_load_type("unknown");
        in.fleet.status(bad);
    }
    SECTION("offline update carries an older State") {
        auto offline = state(9);
        offline.set_connection(fms::v1::CONNECTION_STATE_OFFLINE);
        in.fleet.status(offline);
    }
    SECTION("older passport revision with a newer header") {
        in.fleet.status(state(11, 10000));
        in.fleet.status(state(12, 10000));
        in.fleet.registered(spec());
        CHECK(in.requests.size() == 1);
    }
    SECTION("localization lost") {
        auto bad = state(11);
        bad.set_localized(false);
        in.fleet.status(bad);
    }
    SECTION("excluded from registry") { in.fleet.keep_only({}); }
    SECTION("excluded explicitly") { in.fleet.exclude("R6"); }
    SECTION("session epoch changed") {
        auto next = state(11);
        next.mutable_observed_order()->mutable_sample()->set_observation_epoch(4);
        in.fleet.status(next);
    }
    CHECK_FALSE(map.current(old->id()));
    fails_with(map.begin(fixture::context), MapFailure::IncompleteInputs);
    CHECK(map.state() == prior);
    CHECK(in.registry.find("annex")->inputs_available());
}

TEST_CASE("An unlocated registration blocks all maps until its map is known") {
    Inputs in;
    in.load();
    in.maps.save("annex", 1, document());
    in.fleet.registered(spec());
    auto& floor = *in.registry.find("floor");
    auto& annex = *in.registry.find("annex");
    CHECK_FALSE(floor.inputs_available());
    CHECK_FALSE(annex.inputs_available());
    in.fleet.status(state());
    CHECK_FALSE(floor.inputs_available());
    CHECK(annex.inputs_available());
    in.reply(0);
    CHECK(floor.inputs_available());
    CHECK(annex.inputs_available());
}

TEST_CASE("A repeated stream snapshot does not prove a new State after disconnect") {
    Inputs in;
    auto& map = in.ready();
    in.fleet.open_stream({});
    in.fleet.open_stream(fixture::session.dispatch_instance);
    in.fleet.status(state());
    in.fleet.registry_ready(true);
    CHECK_FALSE(map.inputs_available());
    in.fleet.status(state(11));
    CHECK(map.inputs_available());
    CHECK(map.observation("R6")->sequence == 2);
}

TEST_CASE("Changing maps does not release the former location or grant work on the destination") {
    Inputs in;
    auto& map = in.ready();
    in.maps.save("annex", 1, document());
    maps_test::review(map);
    const auto prior = map.state();
    auto moved = state(11);
    moved.mutable_pose()->set_map_id("annex");
    in.fleet.status(moved);
    CHECK_FALSE(map.inputs_available());
    CHECK_FALSE(in.registry.find("annex")->inputs_available());
    CHECK(map.state() == prior);
    in.fleet.status(state(12));
    CHECK_FALSE(map.inputs_available());
    CHECK_FALSE(in.registry.find("annex")->inputs_available());
}

TEST_CASE("A working map never substitutes for the live map or a new State") {
    auto robot = spec();
    auto sample = state();
    robot.clear_assigned_map_id();
    CHECK(robot_map::restriction(robot, &sample) == "MAP_NOT_ASSIGNED");
    CHECK(robot_map::conflict(robot, "floor") == "MAP_NOT_ASSIGNED");
    robot.set_assigned_map_id("annex");
    CHECK(robot_map::restriction(robot, &sample) == "MAP_MISMATCH");
    CHECK(robot_map::conflict(robot, "floor") == "MAP_MISMATCH");
    CHECK(robot_map::conflict(robot, "annex").empty());
    robot.set_assigned_map_id("floor");
    *robot.mutable_assigned_at() = sample.last_state_at();
    CHECK(robot_map::restriction(robot, &sample) == "WAITING_FOR_STATE");
    *sample.mutable_last_state_at() = TimeUtil::MillisecondsToTimestamp(20901);
    CHECK(robot_map::restriction(robot, &sample).empty());
    sample.set_registration_id("previous");
    CHECK_FALSE(robot_map::after_assignment(robot, sample));
}

TEST_CASE("A map edit revokes work and charging while protecting the physical location") {
    Inputs in;
    auto& map = in.ready();
    auto edited = spec();
    edited.set_assigned_map_id("annex");
    edited.set_config_revision(2);
    in.fleet.registered(edited);
    in.fleet.registered(spec());
    in.idle();
    const auto work = map.begin(fixture::context).value();
    REQUIRE(work->inputs.assignments.robots.size() == 1);
    const auto& candidate = work->inputs.assignments.robots.front();
    CHECK(candidate.unavailability_reason == "MAP_MISMATCH");
    CHECK(candidate.allowed_mission_types.empty());
    CHECK(work->inputs.traffic.robots.front().stationary.has_value());
}

TEST_CASE("Only a new observation on the assigned floor confirms departure") {
    Inputs in;
    auto& prior = in.ready();
    in.maps.save("annex", 1, document());
    maps_test::review(prior);
    REQUIRE(in.fleet.may_reassign("R6"));
    auto edited = spec();
    edited.set_assigned_map_id("annex");
    *edited.mutable_assigned_at() = TimeUtil::MillisecondsToTimestamp(20901);
    in.fleet.registered(edited);
    REQUIRE(prior.tracks_robot("R6"));
    in.fleet.status(state(11));
    REQUIRE(prior.tracks_robot("R6"));
    auto moved = state(12);
    moved.mutable_pose()->set_map_id("annex");
    *moved.mutable_last_state_at() = TimeUtil::MillisecondsToTimestamp(20902);
    in.fleet.status(moved);
    CHECK_FALSE(prior.tracks_robot("R6"));
    CHECK(in.registry.find("annex")->observation("R6"));
}

TEST_CASE("A different registration cannot publish a State into this session") {
    Inputs in;
    in.load();
    auto current = spec();
    current.set_registration_id("current");
    in.fleet.registered(current);
    auto stale = state(40);
    stale.set_registration_id("old");
    in.fleet.status(stale);
    CHECK(in.requests.empty());
    auto fresh = state(1);
    fresh.set_registration_id("current");
    in.fleet.status(fresh);
    REQUIRE(in.requests.size() == 1);
    in.reply(0);
    in.fleet.status(stale);
    REQUIRE(in.registry.find("floor")->observation("R6"));
    CHECK(in.registry.find("floor")->observation("R6")->state.stamp.header_id == 1);
}

TEST_CASE("Traffic is scoped to the registration and the active map, including the State deadline") {
    Inputs in;
    in.load();
    in.maps.save("annex", 1, document());
    auto robot = spec();
    robot.set_registration_id("reg-6");
    in.fleet.registered(robot);
    auto live = state();
    live.set_registration_id("reg-6");
    in.fleet.status(live);
    in.idle();
    in.reply(0);
    REQUIRE(in.fleet.traffic_roster("annex").members.empty());
    const auto& map = *in.registry.find("floor");
    const auto revision = map.input_revision();
    api::TrafficSnapshot snapshot{"control", 12, "floor-1", in.now, 500ms,
                                  map.traffic_frame(), in.fleet.traffic_roster("floor")};
    const auto view = api::traffic_json(snapshot);
    REQUIRE(view.at("participants").size() == 1);
    const auto& participant = view.at("participants").at(0);
    CHECK(participant.at("registrationId") == "reg-6");
    CHECK(participant.at("loadsKnown") == true);
    CHECK(participant.at("loads").empty());
    CHECK(participant.at("reconciliation") == "CURRENT");
    CHECK(view.at("mapVersion") == 7);
    CHECK(view.at("mapInstanceId") == "floor-1");
    CHECK(view.at("revision") == 12);
    CHECK(map.input_revision() == revision);
    SECTION("State expires without another status") {
        snapshot.captured.wall += 500ms;
        snapshot.captured.elapsed += 500ms;
        const auto stale = api::traffic_json(snapshot);
        CHECK(stale.at("complete") == false);
        CHECK(stale.at("validUntil") == stale.at("capturedAt"));
        CHECK(stale.at("waits").is_null());
        CHECK(stale.at("participants").at(0).at("reconciliation") != "CURRENT");
    }
    SECTION("new registration does not inherit rights or telemetry") {
        robot.set_registration_id("reg-new");
        in.fleet.registered(robot);
        snapshot.roster = in.fleet.traffic_roster("floor");
        CHECK_FALSE(api::linked(snapshot, "R6"));
        const auto replaced = api::traffic_json(snapshot);
        CHECK(replaced.at("complete") == false);
        CHECK(replaced.at("participants").at(0).at("registrationId") == "reg-new");
        CHECK(replaced.at("participants").at(0).at("loads").is_null());
    }
    SECTION("a new stream has no prior session State") {
        in.fleet.open_stream("dispatch-2");
        snapshot.roster = in.fleet.traffic_roster("floor");
        const auto reset = api::traffic_json(snapshot);
        CHECK(reset.at("dispatchInstanceId") == "dispatch-2");
        CHECK(reset.at("complete") == false);
        CHECK(reset.at("participants").at(0).at("lastStateAt").is_null());
    }
}

TEST_CASE("Availability distinguishes a missing node from an unconfirmed map write") {
    auto robot = state();
    robot.set_traffic_body_radius(0.6);
    robot.mutable_power()->set_state_of_charge(70.);
    const MapPosition origin{0., 0., {}};
    CHECK(availability_of(&robot, 15., origin).state() == db::AVAILABILITY_STATE_IDLE);
    const auto reason = [&](const MapLocation& location) {
        const auto result = availability_of(&robot, 15., location);
        REQUIRE(result.state() == db::AVAILABILITY_STATE_NOT_READY);
        REQUIRE(result.reasons_size() == 1);
        return result.reasons(0).code();
    };
    CHECK(reason(std::unexpected(LocationIssue::Reconciling)) == "MAP_UPDATING");
    CHECK(reason(std::unexpected(LocationIssue::UnknownMap)) == "UNKNOWN_MAP");
    CHECK(reason(std::unexpected(LocationIssue::UnknownNode)) == "NOT_ON_GRAPH");
    robot.mutable_pose()->set_x(2.);
    CHECK(reason(origin) == "NOT_ON_GRAPH");
}

TEST_CASE("State and assignment access are independent of each other") {
    Inputs in;
    auto& map = in.ready();
    db::RobotAvailability unavailable;
    unavailable.set_state(db::AVAILABILITY_STATE_NOT_READY);
    unavailable.add_reasons()->set_code("LOW_BATTERY");
    in.fleet.availability("R6", unavailable);
    const auto work = map.begin(fixture::context).value();
    const auto& candidate = work->inputs.assignments.robots.front();
    CHECK(candidate.unavailability_reason == "LOW_BATTERY");
    REQUIRE(candidate.allowed_mission_types.size() == 1);
    CHECK(candidate.allowed_mission_types.front() == mission_planning_core::MissionType::Charging);
    CHECK(map.observation("R6")->state.facts.charge_percent == 70.);
    CHECK(map.observation("R6")->state.facts.charging_limits.critical_percent == 10.);
    CHECK(work->inputs.traffic.robots.front().stationary.has_value());
}

} // namespace
} // namespace fleet_control::planning::fleet_test
