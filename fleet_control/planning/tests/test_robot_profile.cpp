#include "RobotFixture.hpp"

#include "mission_planning_core/MissionPlanner.hpp"

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fleet_control::planning::robot::test {
namespace {

namespace mission = mission_planning_core;
namespace vda = vda5050;
using namespace std::chrono_literals;

TEST_CASE("A COMPASS passport supplies its offset mechanical contour and robot-specific limits") {
    auto sheet = passport();
    auto& vertices = sheet.mobile_robot_geometry.envelopes2d->back().vertices;
    vertices.push_back(vertices.front());
    const auto result = parse(sheet);
    REQUIRE(result.has_value());
    REQUIRE(result->geometry.body.size() == 1);
    CHECK(result->geometry.body.front().size() == 4);
    CHECK(result->geometry.body.front().front() == traffic_planning_core::Point{-0.5, -0.3});
    CHECK(result->geometry.height_m == 0.5);
    CHECK(result->geometry.can_rotate_in_place);
    CHECK(result->maximum_speed_mps == 1.5);
    CHECK(result->supports_edge_speed);
    CHECK(result->charging.critical_percent == 10.);
    CHECK(result->charging.minimum_percent == 30.);
    CHECK(result->charging.maximum_percent == 90.);
    CHECK_FALSE(result->charging.minimum_time.has_value());
}

TEST_CASE("The adapter does not invent optional robot capabilities or a minimum charging time") {
    auto sheet = passport();
    sheet.type_specification.mobile_robot_kinematics = "THREE_WHEEL";
    sheet.protocol_features.optional_parameters.clear();
    sheet.mobile_robot_configuration->battery_charging->minimum_charging_time = 0;
    sheet.load_specification = {};
    auto result = parse(sheet);
    REQUIRE(result.has_value());
    CHECK_FALSE(result->geometry.can_rotate_in_place);
    CHECK_FALSE(result->supports_edge_speed);
    CHECK(result->charging.minimum_time == 0s);
    const auto capabilities = result->capabilities();
    CHECK(capabilities.equipment.empty());
    CHECK(capabilities.transfers.empty());
    CHECK(capabilities.load_positions.empty());
    CHECK(capabilities.load_profiles.empty());
    CHECK(prepare_robot(*result, unloaded()).has_value());
    auto unknown = unloaded();
    unknown.loads.reset();
    const auto unverified = prepare_robot(*result, unknown);
    REQUIRE_FALSE(unverified.has_value());
    CHECK(unverified.error().code == RobotError::UnboundedLoad);
}

TEST_CASE("One action yields independent signatures for its declared scopes") {
    auto sheet = passport();
    auto& action = sheet.protocol_features.mobile_robot_actions.front();
    action.action_scopes = {vda::ActionScope::Edge, vda::ActionScope::Zone,
                            vda::ActionScope::Instant, vda::ActionScope::Node};
    const auto result = parse(sheet);
    REQUIRE(result.has_value());
    const auto robot = result->capabilities();
    CHECK(robot.robot_class == "CARRIER");
    REQUIRE(robot.actions.size() == 4);
    CHECK(robot.actions[0].scope == mission::ActionScope::Edge);
    CHECK(robot.actions[1].scope == mission::ActionScope::Zone);
    CHECK(robot.actions[2].scope == mission::ActionScope::Instant);
    CHECK(robot.actions[3].scope == mission::ActionScope::Node);
    for (const auto& signature : robot.actions) {
        CHECK(signature.type == "pick");
        CHECK(signature.parameter_keys == std::vector<std::string>{"lhd"});
    }
    REQUIRE(robot.load_profiles.size() == 1);
    const auto& limits = robot.load_profiles.front();
    CHECK(limits.positions.empty());
    CHECK_FALSE(limits.max_mass_kg.has_value());
    CHECK(limits.min_height_m == 0.1);
    CHECK(limits.max_height_m == 0.8);
    CHECK(limits.min_depth_m == 0.2);
    CHECK(limits.max_depth_m == 0.6);
}

TEST_CASE("A missing or malformed passport cannot become a default robot") {
    const auto empty = read_profile(identity, "");
    REQUIRE_FALSE(empty.has_value());
    CHECK(empty.error().code == RobotError::MissingFactsheet);
    const auto malformed = read_profile(identity, "{");
    REQUIRE_FALSE(malformed.has_value());
    CHECK(malformed.error().code == RobotError::InvalidFactsheet);
    auto document = vda::json(passport());
    SECTION("required mass") { document["typeSpecification"].erase("maximumLoadMass"); }
    SECTION("unknown scope") {
        document["protocolFeatures"]["mobileRobotActions"][0]["actionScopes"] = {"GARAGE"};
    }
    const auto result = read_profile(identity, document.dump());
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == RobotError::InvalidFactsheet);
}

TEST_CASE("A passport must identify the registered robot and protocol version") {
    auto sheet = passport();
    auto error = RobotError::WrongRobot;
    SECTION("serial number") { sheet.header.serial_number = "107"; }
    SECTION("manufacturer") { sheet.header.manufacturer = "other"; }
    SECTION("version") { sheet.header.version = "2.1.0"; error = RobotError::UnsupportedVersion; }
    const auto result = parse(sheet);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == error);
    CHECK(result.error().robot_id == "R6");
}

TEST_CASE("Charging time in the robot passport is measured in whole seconds") {
    auto sheet = passport();
    sheet.mobile_robot_configuration->battery_charging->minimum_charging_time = 300;
    const auto result = parse(sheet);
    REQUIRE(result.has_value());
    CHECK(result->charging.minimum_time == 300s);
}

TEST_CASE("Invalid charging time cannot be truncated or converted into a very long delay") {
    auto document = vda::json(passport());
    auto& time = document["mobileRobotConfiguration"]["batteryCharging"]["minimumChargingTime"];
    SECTION("negative") { time = -1; }
    SECTION("fractional") { time = 0.5; }
    SECTION("above uint32") { time = 4294967296ULL; }
    const auto result = read_profile(identity, document.dump());
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == RobotError::InvalidCapability);
}

TEST_CASE("A protection field or unverified body centre cannot replace the mechanical contour") {
    auto sheet = passport();
    auto& envelopes = *sheet.mobile_robot_geometry.envelopes2d;
    auto error = RobotError::InvalidBody;
    SECTION("only scanner field") { envelopes.pop_back(); error = RobotError::MissingBody; }
    SECTION("length and width only") {
        sheet.mobile_robot_geometry.envelopes2d.reset();
        error = RobotError::MissingBody;
    }
    SECTION("two different contours with the same id") {
        envelopes.front().envelope2d_id = "mechanical";
    }
    SECTION("smaller than the declared body") { sheet.physical_parameters.length = 1.2; }
    SECTION("self intersection") { std::swap(envelopes.back().vertices[1], envelopes.back().vertices[2]); }
    const auto result = parse(sheet);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == error);
}

TEST_CASE("Invalid capabilities are isolated before the fleet snapshot is assembled") {
    auto sheet = passport();
    auto& set = sheet.load_specification.load_sets->front();
    SECTION("bad speed") { sheet.physical_parameters.maximum_speed = 0.; }
    SECTION("duplicate slot") { sheet.load_specification.load_positions->push_back("front"); }
    SECTION("foreign position") { set.load_positions = std::vector<std::string>{"rear"}; }
    SECTION("negative mass") { set.maximum_weight = -1.; }
    SECTION("impossible range") { set.maximum_loadhandling_depth = 0.15; }
    SECTION("invalid load shape") { set.load_dimensions->length = 0.; }
    SECTION("invalid charging thresholds") {
        sheet.mobile_robot_configuration->battery_charging->critical_low_charging_level = 31.;
    }
    const auto result = parse(sheet);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == RobotError::InvalidCapability);
    CHECK_FALSE(result.error().field.empty());
}

TEST_CASE("The mission core applies the known common and per-load limits to the same candidate") {
    auto sheet = passport();
    auto& rule = sheet.load_specification.load_sets->front();
    rule.load_positions = std::vector<std::string>{};
    std::optional<double> kg = 900.;
    bool allowed = false;
    bool carrying = false;
    SECTION("common limit only") { allowed = true; }
    SECTION("above the common limit") { kg = 1100.; }
    SECTION("above the type limit") { rule.maximum_weight = 800.; }
    SECTION("zero capacity is a real limit") { sheet.type_specification.maximum_load_mass = 0.; }
    SECTION("mass omitted by the mission") { kg.reset(); allowed = true; }
    SECTION("the only slot is already occupied") { carrying = true; kg = 50.; }
    const auto profile = parse(sheet);
    REQUIRE(profile.has_value());
    auto inputs = prepare_robot(*profile, carrying ? loaded() : unloaded());
    REQUIRE(inputs.has_value());
    REQUIRE(inputs->assignment.has_value());
    auto& robot = *inputs->assignment;
    CHECK(robot.availability == mission::Availability::Unknown);
    robot.availability = mission::Availability::Ready;
    robot.start_node_id = "A";
    robot.allowed_mission_types = {mission::MissionType::Work};
    mission::AssignmentSnapshot queue{{"factory", 1, 1}, {}, {robot}, {}, {}};
    auto& job = queue.missions.emplace_back();
    job.mission_id = "M";
    auto& step = job.requirements.steps.emplace_back();
    step.target_id = "pickup";
    step.arrivals.push_back({"B", {}});
    step.load_operations.push_back({mission::LoadAction::Pick, {"2", "EPAL", kg, {}, "front"}});
    const auto batch = mission::MissionPlanner{}.prepare_candidates(queue);
    REQUIRE(batch.has_value());
    CHECK(batch->candidates.size() == (allowed ? 1u : 0u));
}

} // namespace
} // namespace fleet_control::planning::robot::test
