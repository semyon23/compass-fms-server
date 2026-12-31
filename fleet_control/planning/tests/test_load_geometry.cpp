#include "RobotFixture.hpp"

#include "traffic_planning_core/TrafficPlanner.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>
#include <numbers>

namespace fleet_control::planning::robot::test {
namespace {

namespace traffic = traffic_planning_core;
namespace mission = mission_planning_core;
using namespace std::chrono_literals;

TEST_CASE("An empty state and missing load observations produce different planning inputs") {
    const auto profile = parse(passport()).value();
    auto state = unloaded();
    const auto empty = prepare_robot(profile, state);
    REQUIRE(empty.has_value());
    REQUIRE(empty->assignment.has_value());
    CHECK(empty->assignment->current_loads.empty());
    REQUIRE(empty->motion.geometry->loads.has_value());
    CHECK(empty->motion.geometry->loads->empty());
    CHECK_FALSE(empty->motion.load_speed_limit_mps.has_value());
    const auto bare = traffic::make_footprint(profile.geometry, *empty->motion.geometry);
    REQUIRE(bare.has_value());
    CHECK(bare->physical().size() == 1);

    state.loads.reset();
    const auto unknown = prepare_robot(profile, state);
    REQUIRE(unknown.has_value());
    CHECK_FALSE(unknown->assignment.has_value());
    CHECK_FALSE(unknown->motion.geometry->loads.has_value());
    CHECK(unknown->motion.load_speed_limit_mps == 0.5);
    const auto protected_body = traffic::make_footprint(profile.geometry, *unknown->motion.geometry);
    REQUIRE(protected_body.has_value());
    CHECK(protected_body->physical().size() == 2);
    CHECK(protected_body->height_m() == 1.2);
}

TEST_CASE("The cargo type and position resolve the offset footprint and speed of a pallet") {
    const auto profile = parse(passport()).value();
    const auto result = prepare_robot(profile, loaded());
    REQUIRE(result.has_value());
    REQUIRE(result->assignment.has_value());
    REQUIRE(result->assignment->current_loads.size() == 1);
    const auto& cargo = result->assignment->current_loads.front();
    CHECK(cargo.load_id == "1");
    CHECK(cargo.mass_kg == 900.);
    CHECK(cargo.position == "front");
    CHECK_FALSE(cargo.dimensions.has_value());
    CHECK(result->motion.max_speed_mps == 1.5);
    CHECK(result->motion.load_speed_limit_mps == 0.5);
    const auto shape = traffic::make_footprint(profile.geometry, *result->motion.geometry);
    REQUIRE(shape.has_value());
    const auto area = traffic::occupy(*shape, {});
    REQUIRE(area.has_value());
    CHECK(area->project(0.).minimum == Catch::Approx(-0.75));
}

TEST_CASE("A measured load retains its actual offset, angle and unknown vertical clearance") {
    const auto profile = parse(passport()).value();
    auto state = loaded();
    auto& load = state.loads->front();
    load.cargo.dimensions = mission::Dimensions{1., 0.6};
    load.reference = LoadReference{{0.4, -0.5}, 0.2, std::numbers::pi / 2.};
    const auto result = prepare_robot(profile, state);
    REQUIRE(result.has_value());
    const auto shape = traffic::make_footprint(profile.geometry, *result->motion.geometry);
    REQUIRE(shape.has_value());
    CHECK_FALSE(shape->height_m().has_value());
    const auto area = traffic::occupy(*shape, {}).value();
    CHECK(area.project(0.).maximum == Catch::Approx(0.7));
    CHECK(area.project(std::numbers::pi / 2.).minimum == Catch::Approx(-1.));
}

TEST_CASE("Without a box orientation all rotations around the reference point are protected") {
    const auto profile = parse(passport()).value();
    auto state = loaded();
    auto& load = state.loads->front();
    load.reference = LoadReference{{0., 0.}, 0., {}};
    load.cargo.dimensions = mission::Dimensions{1.2, 0.8};
    const auto result = prepare_robot(profile, state);
    REQUIRE(result.has_value());
    const auto shape = traffic::make_footprint(profile.geometry, *result->motion.geometry).value();
    const auto area = traffic::occupy(shape, {}).value();
    CHECK(area.project(std::numbers::pi / 2.).maximum == Catch::Approx(std::hypot(0.6, 0.4)));
}

TEST_CASE("An ambiguous position retains both footprints and the strictest load speed") {
    auto sheet = passport();
    sheet.load_specification.load_positions->push_back("rear");
    auto& rules = *sheet.load_specification.load_sets;
    rules.front().load_positions = std::vector<std::string>{"front"};
    auto rear = rules.front();
    rear.set_name = "rear";
    rear.load_positions = std::vector<std::string>{"rear"};
    rear.bounding_box_reference->x = -1.;
    rear.maximum_speed = 0.25;
    rules.push_back(rear);
    const auto profile = parse(sheet).value();
    auto state = loaded();
    SECTION("known front") {
        const auto result = prepare_robot(profile, state).value();
        CHECK(result.motion.geometry->loads->size() == 1);
        CHECK(result.motion.load_speed_limit_mps == 0.5);
    }
    SECTION("both alternatives") {
        state.loads->front().cargo.position.reset();
        const auto result = prepare_robot(profile, state).value();
        CHECK(result.motion.geometry->loads->size() == 2);
        CHECK(result.motion.load_speed_limit_mps == 0.25);
        CHECK(result.assignment->current_loads.size() == 1);
    }
    SECTION("two different loads") {
        state.loads->push_back({{"2", "EPAL", 10., {}, "rear"}, {}});
        const auto result = prepare_robot(profile, state).value();
        CHECK(result.motion.geometry->loads->size() == 2);
        CHECK(result.motion.load_speed_limit_mps == 0.25);
        CHECK(result.assignment->current_loads.size() == 2);
    }
}

TEST_CASE("An incomplete passport cannot silently shrink an unknown or partially measured load") {
    auto sheet = passport();
    auto& rules = *sheet.load_specification.load_sets;
    auto partial = rules.front();
    partial.set_name = "alternative";
    partial.bounding_box_reference.reset();
    rules.push_back(partial);
    const auto profile = parse(sheet).value();
    REQUIRE(profile.geometry.possible_loads.empty());
    auto state = loaded();
    SECTION("unknown inventory") { state.loads.reset(); }
    SECTION("one unbounded alternative") {}
    SECTION("position is reported by the robot") {
        state.loads->front().reference = LoadReference{{0.2, 0.}, 0., 0.};
        CHECK(prepare_robot(profile, state).has_value());
        return;
    }
    const auto result = prepare_robot(profile, state);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == RobotError::UnboundedLoad);
}

TEST_CASE("Invalid current loads cannot participate in planning") {
    auto sheet = passport();
    sheet.load_specification.load_positions->push_back("rear");
    auto state = loaded();
    SECTION("duplicate position") { state.loads->push_back({{"2", "EPAL", {}, {}, "front"}, {}}); }
    SECTION("duplicate identifier") { state.loads->push_back({{"1", "EPAL", {}, {}, "rear"}, {}}); }
    SECTION("unknown position") { state.loads->front().cargo.position = "side"; }
    SECTION("unknown type") { state.loads->front().cargo.load_type = "pallet-B"; }
    SECTION("negative mass") { state.loads->front().cargo.mass_kg = -1.; }
    SECTION("nonfinite reference") {
        state.loads->front().reference = LoadReference{{0., 0.}, 0., std::numeric_limits<double>::infinity()};
    }
    const auto result = prepare_robot(parse(sheet).value(), state);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == RobotError::InvalidLoad);
}

TEST_CASE("A position and load type alone cannot define the simulator payload after pick") {
    auto sheet = passport();
    auto& rule = sheet.load_specification.load_sets->front();
    rule.load_dimensions.reset();
    rule.bounding_box_reference.reset();
    rule.maximum_speed.reset();
    const auto profile = parse(sheet).value();
    CHECK(prepare_robot(profile, unloaded()).has_value());
    auto state = loaded();
    auto& load = state.loads->front();
    load.cargo.mass_kg.reset();
    const auto unbounded = prepare_robot(profile, state);
    REQUIRE_FALSE(unbounded.has_value());
    CHECK(unbounded.error().code == RobotError::UnboundedLoad);
    CHECK(unbounded.error().field == "loads.loadDimensions");

    load.reference = LoadReference{{0.1, 0.}, 0.5, 0.};
    load.cargo.dimensions = mission::Dimensions{1.2, 0.8, 1.};
    const auto known = prepare_robot(profile, state);
    REQUIRE(known.has_value());
    CHECK(known->motion.geometry->loads->front().top_height_m == 1.5);
    CHECK_FALSE(known->assignment->current_loads.front().mass_kg.has_value());
}

TEST_CASE("Observations and geometry profiles stay bound to the same robot and passport revision") {
    const auto profile = parse(passport()).value();
    auto state = loaded();
    auto error = RobotError::StaleFactsheet;
    SECTION("another robot") { state.robot_id = "R7"; error = RobotError::WrongRobot; }
    SECTION("old revision") { state.factsheet_at -= 1ms; }
    SECTION("new revision") {
        state.factsheet_at += 1ms;
        auto newer = identity;
        newer.factsheet_at = state.factsheet_at;
        const auto updated = read_profile(newer, vda5050::json(passport()).dump()).value();
        CHECK(updated.geometry.id != profile.geometry.id);
    }
    const auto result = prepare_robot(profile, state);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().code == error);
}

TEST_CASE("The traffic planner uses the reported load limit and checks the loaded height") {
    const auto profile = parse(passport()).value();
    auto inputs = prepare_robot(profile, loaded()).value();
    inputs.motion.node_id = "A";
    traffic::NetworkDefinition map{
        .nodes = {{"A", {0., 0.}}, {"B", {4., 0.}}},
        .edges = {{"ab", "A", "B", {}, 1.}}
    };
    double clearance_m = 1.3;
    SECTION("eight seconds at half a metre per second") {}
    SECTION("a low bridge excludes the loaded robot") { clearance_m = 1.; }
    map.edges.front().max_height = clearance_m;
    const traffic::TrafficPlanner planner;
    const auto environment = planner.prepare_environment({"floor", 1, 1}, map, {profile.geometry}).value();
    const traffic::PlanningSnapshot snapshot{{environment.id, 1}, {}, {}, {inputs.motion}};
    const traffic::PlanningState state;
    const auto route = planner.evaluate_route({environment, snapshot, state}, {"probe", "R6", "B"});
    if (clearance_m == 1.) {
        REQUIRE_FALSE(route.has_value());
        CHECK(route.error() == traffic::PlanningError::NoRoute);
        return;
    }
    REQUIRE(route.has_value());
    CHECK(route->travel_time == 8s);
}

} // namespace
} // namespace fleet_control::planning::robot::test
