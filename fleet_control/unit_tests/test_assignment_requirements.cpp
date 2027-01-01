#include "assignment/PlanningAssignments.hpp"
#include "maps/PlanningMaps.hpp"
#include "missions/MissionLifecycle.hpp"
#include "planning/tests/AssignmentFixture.hpp"
#include "unit_tests/MissionFixture.hpp"

namespace fleet_control::planning::assignment_test {
namespace {

using nlohmann::json;

TEST_CASE("Submitted actions use the assignment parser before storage") {
    json pick{{"actionType", "pick"}, {"loadRequirements", {{"massKg", 12.}}}};
    CHECK(requirements::valid_requirements(pick));
    pick["loadRequirements"]["massKg"] = -1.;
    CHECK_FALSE(requirements::valid_requirements(pick));
    CHECK(requirements::invalid_field(pick) == "loadRequirements.massKg");
    pick["loadRequirements"] = {{"position", "Automatic"}};
    CHECK(requirements::invalid_field(pick) == "loadRequirements.position");
    pick["loadRequirements"] = {{"position", "forks"}};
    pick["actionType"] = "turn";
    CHECK_FALSE(requirements::valid_requirements(pick));
}

json dock() {
    return json::parse(R"({"stations":[{
        "id":"dock", "interactionNodeIds":["A"],
        "compassRequirements":{"version":1,
            "station":{"requiredEquipment":["lift"],"allowedRobotIds":["R6","R7"],
                       "allowedRobotClasses":["CARRIER"],"maxLoadMassKg":1000},
            "approaches":{"A":{"requiredEquipment":["lift","scanner"],"allowedRobotIds":["R6"],
                               "transferMethod":"fork","transferSide":"front","transferHeightM":0.2,
                               "transferDepthM":1.0,"maxLoadMassKg":800}}
        }
    }]})");
}

Mission pickup() {
    auto job = mission_fixture::request("pickup");
    job.steps[0].node_id = "dock";
    job.steps[0].actions = json::parse(R"([{
        "actionType":"pick",
        "actionParameters":[{"key":"loadId","value":"box"},{"key":"loadType","value":"EPAL"},
                            {"key":"lhd","value":"front"}],
        "loadRequirements":{"position":"front","dimensions":{"lengthM":1.2,"widthM":0.8}}
    }])");
    return job;
}

TEST_CASE("Mission and station constraints stay separate from the robot action parameters") {
    MissionCatalog catalog;
    auto job = pickup();
    job.required_equipment = {"scale"};
    REQUIRE(catalog.accept(mission_from_json(mission_json(job))));
    CHECK_FALSE(same_request(*catalog.latest("pickup"), pickup()));
    const auto map = prepare(original);
    const auto input = assignment::project(map, requirements::read_stations(dock()), catalog);
    REQUIRE(input.deferred.empty());
    const auto& job_input = input.queue.missions.at(0);
    CHECK(job_input.requirements.required_equipment == job.required_equipment);
    REQUIRE(job_input.requirements.steps.size() == 2);
    const auto& first = job_input.requirements.steps.front();
    REQUIRE(first.target_id == "dock");
    CHECK(first.arrivals.at(0).node_id == "A");
    const auto& rules = first.arrivals.at(0).station;
    CHECK(rules.required_equipment == std::vector<std::string>{"lift", "scanner"});
    REQUIRE(rules.allowed_robot_ids);
    CHECK(*rules.allowed_robot_ids == std::vector<std::string>{"R6"});
    CHECK(rules.allowed_robot_classes == std::vector<std::string>{"CARRIER"});
    CHECK(rules.transfer_method == "fork");
    CHECK(rules.transfer_side == "front");
    CHECK(rules.transfer_height_m == 0.2);
    CHECK(rules.transfer_depth_m == 1.);
    CHECK(rules.max_load_mass_kg == 800.);
    const auto& action = first.required_actions.at(0);
    CHECK(action.type == "pick");
    CHECK(action.scope == mission::ActionScope::Node);
    CHECK(action.parameter_keys == std::vector<std::string>{"loadId", "loadType", "lhd"});
    const auto& operation = first.load_operations.at(0);
    CHECK(operation.action == mission::LoadAction::Pick);
    CHECK(operation.load.load_id == "box");
    CHECK(operation.load.load_type == "EPAL");
    CHECK(operation.load.position == "front");
    CHECK_FALSE(operation.load.mass_kg);
    REQUIRE(operation.load.dimensions);
    CHECK(*operation.load.dimensions == mission::Dimensions{1.2, 0.8, {}});
    CHECK(catalog.latest("pickup")->steps.front().actions == job.steps.front().actions);
}

TEST_CASE("A broken station or cargo declaration holds only the affected request") {
    auto body = dock();
    auto& data = body["stations"][0]["compassRequirements"];
    auto job = pickup();
    auto& load = job.steps[0].actions[0]["loadRequirements"];
    SECTION("unsupported version") { data["version"] = 2; }
    SECTION("unknown approach") { data["approaches"]["X"] = json::object(); }
    SECTION("relaxed mass limit") { data["approaches"]["A"]["maxLoadMassKg"] = 1100; }
    SECTION("different robot group") { data["approaches"]["A"]["allowedRobotIds"] = {"R8"}; }
    SECTION("missing dimension") { load["dimensions"].erase("widthM"); }
    SECTION("invalid weight") { load["massKg"] = -1; }
    SECTION("conflicting load position") { load["position"] = "rear"; }

    MissionCatalog catalog;
    REQUIRE(catalog.accept(job));
    REQUIRE(catalog.accept(mission_fixture::request("valid")));
    const auto input = assignment::project(prepare(original), requirements::read_stations(body), catalog);
    REQUIRE(input.deferred.contains("pickup"));
    REQUIRE(input.queue.missions.size() == 1);
    CHECK(input.queue.missions.front().mission_id == "valid");
    CHECK(catalog.latest("pickup")->state == "QUEUED");
}

TEST_CASE("Zero load mass is explicit and an empty robot list excludes every robot") {
    auto body = dock();
    body["stations"][0]["compassRequirements"]["approaches"]["A"]["allowedRobotIds"] = json::array();
    auto job = pickup();
    job.steps[0].actions[0]["loadRequirements"]["massKg"] = 0;
    MissionCatalog catalog;
    REQUIRE(catalog.accept(job));
    const auto input = assignment::project(prepare(original), requirements::read_stations(body), catalog);
    const auto& step = input.queue.missions.at(0).requirements.steps.at(0);
    CHECK(step.load_operations.at(0).load.mass_kg == 0.);
    REQUIRE(step.arrivals.at(0).station.allowed_robot_ids);
    CHECK(step.arrivals.at(0).station.allowed_robot_ids->empty());
}

TEST_CASE("A restriction on a later step filters the pair before route estimation") {
    PlanningRegistry registry;
    auto& map = add(registry);
    park(map);
    MissionCatalog catalog;
    auto job = mission_fixture::request();
    job.steps[1].actions = json::array({{{"actionType", "unsupported"}}});
    REQUIRE(catalog.accept(job));
    REQUIRE(assignment::synchronize(map, {}, catalog, {}).empty());
    const auto review = choose(map);
    REQUIRE(review.selection());
    CHECK(proposed(review).empty());
    CHECK(review.metrics().initial_estimates == 0);
    CHECK_FALSE(catalog.has_writes());
}

TEST_CASE("A pickup waits for its source and cannot return to its delivering robot") {
    MissionCatalog catalog;
    auto job = pickup();
    job.steps[0].after_drop_mission_id = "drop";
    REQUIRE(catalog.accept(job));
    const auto map = prepare(original);
    CHECK(assignment::project(map, {}, catalog).deferred.contains("pickup"));
    auto delivery = mission_fixture::request("drop");
    delivery.steps[0].node_id = "dock";
    delivery.steps[0].actions = job.steps[0].actions;
    delivery.steps[0].actions[0]["actionType"] = "drop";
    REQUIRE(mission_lifecycle::assign(delivery, "R6", 2000));
    REQUIRE(catalog.accept(delivery));
    auto input = assignment::project(map, {}, catalog);
    REQUIRE(input.queue.constraints.size() == 1);
    CHECK(input.queue.constraints.front().robot_id == "R6");
    CHECK(input.queue.constraints.front().mission_id == "pickup");
    auto& source = *catalog.find("drop");
    source.state = "COMPLETED";
    source.finished_at_ms = 5000;
    source.step_states[0].state = "COMPLETED";
    source.step_states[0].actions = json::array({{{"actionType","drop"}, {"status","FINISHED"}}});
    catalog.publish(source, 5000, {}, 1);
    REQUIRE(catalog.begin_batch().contains("drop"));
    catalog.acknowledge("drop");
    CHECK_FALSE(catalog.latest("drop"));
    input = assignment::project(map, {}, catalog);
    REQUIRE(input.queue.constraints.size() == 1);
    CHECK(input.queue.constraints.at(0).robot_id == "R6");
    auto& receiver = *catalog.find("pickup");
    REQUIRE(mission_lifecycle::request_cancel(receiver, 6000) == mission_lifecycle::Cancel::ClosedInQueue);
    catalog.publish(receiver, 6000, {}, 0);
    CHECK_FALSE(catalog.drop_source("drop"));
}

TEST_CASE("Only regular queued jobs from the selected floor enter the assignment snapshot") {
    MissionCatalog catalog;
    auto remote = mission_fixture::request("remote");
    remote.map_id = "hall";
    auto service = mission_fixture::request("service");
    service.yield_from = "A";
    REQUIRE(catalog.accept(remote));
    REQUIRE(catalog.accept(service));
    REQUIRE(catalog.accept(mission_fixture::request("work")));
    const auto input = assignment::project(prepare(original), {}, catalog);
    REQUIRE(input.queue.missions.size() == 1);
    CHECK(input.queue.missions.front().mission_id == "work");
}

} // namespace
} // namespace fleet_control::planning::assignment_test
