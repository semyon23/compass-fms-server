#include "Fleet.hpp"

#include <algorithm>
#include <array>
#include <limits>

namespace {

using namespace test_fleet;
using Reason = ExclusionReason;

Load pallet(std::string id, std::optional<double> kg = {}) {
    return {std::move(id), "EPAL", kg, {}, {}};
}

LoadOperation pick(std::string id, std::optional<double> kg = {}) {
    return {LoadAction::Pick, pallet(std::move(id), kg)};
}

LoadOperation drop(std::string id) {
    Load load;
    load.load_id = std::move(id);
    return {LoadAction::Drop, load};
}

struct Carrier : Fleet {
    Carrier() {
        auto& caps = robot().capabilities;
        caps.load_positions = {"front"};
        caps.actions = {{"pick", ActionScope::Node, {}}, {"drop", ActionScope::Node, {}}};
        caps.load_profiles.emplace_back().load_type = "EPAL";
    }

    LoadProfile& profile() { return robot().capabilities.load_profiles.front(); }

    MissionStep& delivery() {
        auto& steps = mission().requirements.steps;
        if (steps.size() == 1) steps.push_back({"delivery", {{"D", {}}}, {}, {}});
        return steps.back();
    }
};

TEST_CASE("Load operations require a device and the corresponding action at the station", "[cargo]") {
    Carrier fleet;
    fleet.first().load_operations = {pick("a")};
    SECTION("no device") {
        fleet.robot().capabilities.load_positions.clear();
        fleet.expect_excluded(Reason::NoLoadDevice);
    }
    SECTION("robot cannot pick") {
        fleet.robot().capabilities.actions.clear();
        fleet.expect_excluded(Reason::UnsupportedAction);
    }
    SECTION("pick is only instantaneous") {
        fleet.robot().capabilities.actions.front().scope = ActionScope::Instant;
        fleet.expect_excluded(Reason::UnsupportedAction);
    }
    SECTION("station can only unload") {
        fleet.station().allowed_actions = {"drop"};
        fleet.expect_excluded(Reason::StationAction);
    }
}

TEST_CASE("One slot can be reused after a drop but cannot hold two loads", "[cargo]") {
    Carrier fleet;
    fleet.first().load_operations = {pick("a"), pick("b"), drop("a"), drop("b")};
    fleet.expect_excluded(Reason::NoFreePosition);
    auto& operations = fleet.first().load_operations;
    std::swap(operations[1], operations[2]);
    CHECK(fleet.candidates().candidates.size() == 1);
    CHECK(fleet.robot().current_loads.empty());
    CHECK(operations[1].load.load_id == "a");
}

TEST_CASE("A split exchange has one approach for both orders", "[cargo]") {
    Carrier fleet;
    fleet.robot().current_loads = {pallet("a", 100)};
    fleet.first().load_operations = {drop("a")};
    fleet.station().allowed_actions = {"drop"};
    auto other = fleet.first().arrivals.front();
    other.node_id = "B";
    other.station.allowed_actions = {"pick"};
    fleet.first().arrivals.push_back(other);
    auto next = fleet.first();
    next.load_operations = {pick("b")};
    next.continues_visit = true;
    auto& steps = fleet.mission().requirements.steps;
    steps.push_back(next);
    const auto denied = fleet.candidates();
    REQUIRE(denied.candidates.empty());
    REQUIRE(denied.exclusions.size() == 1);
    CHECK(denied.exclusions.front().step_index == 0);
    CHECK(denied.exclusions.front().reason == Reason::StationAction);
    for (auto& step : steps) step.arrivals.front().station.allowed_actions.push_back("pick");
    const auto allowed = fleet.candidates();
    REQUIRE(allowed.candidates.size() == 1);
    CHECK(allowed.candidates.front().arrival_node_id == "A");
    fleet.profile().max_mass_kg = 200;
    steps.back().load_operations.front().load.mass_kg = 250;
    const auto overload = fleet.candidates();
    REQUIRE(overload.exclusions.size() == 1);
    CHECK(overload.exclusions.front().step_index == 0);
    CHECK(overload.exclusions.front().operation_index == 1);
    steps.back().target_id = "other";
    CHECK_FALSE(MissionPlanner{}.prepare_candidates(fleet.snapshot).has_value());
}

TEST_CASE("A drop needs a matching onboard load on the correct device", "[cargo]") {
    Carrier fleet;
    fleet.robot().current_loads = {pallet("a", 100)};
    fleet.first().load_operations = {drop("a"), pick("b")};
    CHECK(fleet.candidates().candidates.size() == 1);
    auto& required = fleet.first().load_operations.front().load;
    SECTION("different identifier") {
        required.load_id = "other";
        fleet.expect_excluded(Reason::MissingLoad);
    }
    SECTION("different type") {
        required.load_type = "crate";
        fleet.expect_excluded(Reason::LoadMismatch);
    }
    SECTION("different position") {
        required.position = "rear";
        fleet.expect_excluded(Reason::PositionUnavailable);
    }
    SECTION("unnamed drop") {
        required.load_id.clear();
        CHECK(fleet.candidates().candidates.size() == 1);
    }
    CHECK(fleet.robot().current_loads.front().load_id == "a");
}

TEST_CASE("The same load cannot be picked twice without unloading", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    fleet.first().load_operations = {pick("a"), pick("a")};
    fleet.expect_excluded(Reason::DuplicateLoad);
}

TEST_CASE("Only compatible positions may be used, including positions held before the mission", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    fleet.robot().current_loads = {pallet("old")};
    fleet.robot().current_loads.front().position = "front";
    fleet.first().load_operations = {pick("new")};
    fleet.first().load_operations.front().load.position = "front";
    fleet.expect_excluded(Reason::PositionUnavailable);
    fleet.first().load_operations.front().load.position = "rear";
    CHECK(fleet.candidates().candidates.size() == 1);
}

TEST_CASE("An unconfirmed occupied position is not guessed to enable a specific pickup", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    fleet.robot().current_loads = {pallet("old")};
    fleet.first().load_operations = {pick("new")};
    fleet.first().load_operations.front().load.position = "rear";
    fleet.expect_excluded(Reason::PositionUnavailable);
}

TEST_CASE("Known occupied positions take precedence over unnamed loads regardless of State order", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    auto& aboard = fleet.robot().current_loads;
    aboard = {pallet("a"), pallet("b")};
    aboard.back().position = "front";
    fleet.first().load_operations = {drop("a"), pick("c")};
    fleet.first().load_operations.back().load.position = "rear";
    CHECK(fleet.candidates().candidates.size() == 1);
    std::ranges::reverse(aboard);
    CHECK(fleet.candidates().candidates.size() == 1);
}

TEST_CASE("Multiple permitted positions in a profile can serve one mission", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions = {"front", "middle", "rear"};
    fleet.profile().positions = {"middle", "front"};
    fleet.first().load_operations = {pick("a"), pick("b")};
    fleet.delivery().load_operations = {drop("a")};
    fleet.delivery().load_operations.front().load.position = "middle";
    CHECK(fleet.candidates().candidates.size() == 1);
    fleet.delivery().load_operations.front().load.position = "rear";
    fleet.expect_excluded(Reason::PositionUnavailable);
}

TEST_CASE("Picking the first load must leave a viable position for the next one", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    fleet.first().load_operations = {pick("a")};
    fleet.delivery().load_operations = {pick("b")};
    fleet.delivery().load_operations.front().load.position = "front";
    CHECK(fleet.candidates().candidates.size() == 1);
    fleet.first().load_operations.front().load.position = "front";
    fleet.expect_excluded(Reason::PositionUnavailable);
}

TEST_CASE("Missing mass skips that check only and records the operation once per snapshot", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.max_load_mass_kg = 0;
    fleet.profile().max_mass_kg = 0;
    fleet.station().max_load_mass_kg = 0;
    fleet.first().load_operations = {pick("a"), drop("a"), pick("b", 0)};
    auto other = fleet.robot();
    other.robot_id = "R2";
    fleet.snapshot.robots.push_back(other);
    const auto result = fleet.candidates();
    REQUIRE(result.candidates.size() == 2);
    CHECK(result.missing_masses == std::vector<MissingLoadMass>{{"M1", 0, 0}, {"M1", 0, 1}});

    fleet.first().load_operations.back().load.mass_kg = 1;
    CHECK(fleet.candidates().candidates.empty());
    fleet.first().load_operations.back().load.mass_kg.reset();
    fleet.station().allowed_load_types = {"crate"};
    CHECK(fleet.candidates().candidates.empty());
}

TEST_CASE("The known mass of all carried loads is checked after each pick", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.max_load_mass_kg = 1000;
    fleet.robot().capabilities.load_positions = {"a", "b", "c"};
    fleet.robot().current_loads = {pallet("old", 600)};
    fleet.first().load_operations = {pick("a"), pick("b", 400)};
    CHECK(fleet.candidates().candidates.size() == 1);
    fleet.first().load_operations.back().load.mass_kg = 401;
    fleet.expect_excluded(Reason::RobotMassLimit);
    fleet.first().load_operations = {drop("old"), pick("a", 1000)};
    CHECK(fleet.candidates().candidates.size() == 1);
}

TEST_CASE("Robot, load profile and station impose independent mass limits", "[cargo]") {
    Carrier fleet;
    fleet.first().load_operations = {pick("a", 900)};
    fleet.robot().capabilities.max_load_mass_kg = 1000;
    CHECK(fleet.candidates().candidates.size() == 1);
    SECTION("total allowed weight") {
        fleet.robot().capabilities.max_load_mass_kg = 800;
        fleet.expect_excluded(Reason::RobotMassLimit);
    }
    SECTION("profile maximum") {
        fleet.profile().max_mass_kg = 800;
        fleet.expect_excluded(Reason::ProfileMassLimit);
    }
    SECTION("station maximum for a transfer") {
        fleet.station().max_load_mass_kg = 800;
        fleet.expect_excluded(Reason::StationMassLimit);
    }
    SECTION("known pallet at the destination with only its id requested") {
        fleet.delivery().load_operations = {drop("a")};
        fleet.delivery().arrivals.front().station.max_load_mass_kg = 800;
        fleet.expect_excluded(Reason::StationMassLimit);
    }
}

TEST_CASE("The first known mass at a drop counts exactly once against the total", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    fleet.robot().capabilities.max_load_mass_kg = 500;
    fleet.robot().current_loads = {pallet("a"), pallet("b", 200)};
    fleet.first().load_operations = {drop("a")};
    auto& request = fleet.first().load_operations.front().load;
    request.mass_kg = 301;
    fleet.expect_excluded(Reason::RobotMassLimit);
    request.mass_kg = 300;
    fleet.robot().current_loads.front().mass_kg = 300;
    CHECK(fleet.candidates().candidates.size() == 1);
}

TEST_CASE("A bad mass value is not a missing value", "[cargo]") {
    Carrier fleet;
    fleet.first().load_operations = {pick("a", -1)};
    fleet.expect_excluded(Reason::InvalidLoadData);
    fleet.first().load_operations = {pick("a", std::numeric_limits<double>::quiet_NaN())};
    fleet.expect_excluded(Reason::InvalidLoadData);
    fleet.robot().current_loads = {pallet("a", 100)};
    fleet.first().load_operations = {drop("a")};
    fleet.first().load_operations.front().load.mass_kg = -1;
    fleet.expect_excluded(Reason::InvalidLoadData);
}

TEST_CASE("Height, depth, type and dimensions must fit the same load profile", "[cargo]") {
    Carrier fleet;
    fleet.first().load_operations = {pick("a", 400)};
    fleet.profile().dimensions = Dimensions{1.2, 0.8, 1};
    fleet.profile().min_height_m = 0.3;
    fleet.profile().max_height_m = 0.8;
    fleet.profile().min_depth_m = 0.2;
    fleet.profile().max_depth_m = 0.6;
    fleet.station().transfer_height_m = 0.3;
    fleet.station().transfer_depth_m = 0.6;
    auto& load = fleet.first().load_operations.front().load;
    load.dimensions = Dimensions{1.2, 0.8, 1};
    CHECK(fleet.candidates().candidates.size() == 1);
    SECTION("wrong type") {
        load.load_type = "crate";
        fleet.expect_excluded(Reason::UnsupportedLoadType);
    }
    SECTION("too wide") {
        load.dimensions->width_m = 0.81;
        fleet.expect_excluded(Reason::LoadDimensions);
    }
    SECTION("too deep") {
        fleet.station().transfer_depth_m = 0.61;
        fleet.expect_excluded(Reason::HandlingRange);
    }
    SECTION("no profile satisfies both the mass and the handling range") {
        auto low_capacity = fleet.profile();
        low_capacity.max_mass_kg = 300;
        fleet.profile().min_height_m = 0.4;
        fleet.robot().capabilities.load_profiles.push_back(low_capacity);
        CHECK(fleet.candidates().candidates.empty());
        fleet.robot().capabilities.load_profiles.back().max_mass_kg = 400;
        CHECK(fleet.candidates().candidates.size() == 1);
    }
}

TEST_CASE("Known load dimensions remain binding when the height is missing", "[cargo]") {
    Carrier fleet;
    fleet.profile().dimensions = Dimensions{1.2, 0.8};
    fleet.first().load_operations = {pick("a")};
    auto& size = fleet.first().load_operations.front().load.dimensions;
    size = Dimensions{1.2, 0.8, 1.5};
    CHECK(fleet.candidates().candidates.size() == 1);
    SECTION("width still matters") {
        size->width_m = 0.9;
        fleet.expect_excluded(Reason::LoadDimensions);
    }
    SECTION("a known limit applies to a known height") {
        fleet.profile().dimensions->height_m = 1.;
        fleet.expect_excluded(Reason::LoadDimensions);
    }
    SECTION("an absent height is not a measured zero") {
        fleet.profile().dimensions->height_m = 1.;
        size->height_m.reset();
        CHECK(fleet.candidates().candidates.size() == 1);
    }
}

TEST_CASE("A drop combines known dimensions and rejects contradictory observations", "[cargo]") {
    Carrier fleet;
    auto& onboard = fleet.robot().current_loads.emplace_back(pallet("a"));
    onboard.dimensions = Dimensions{1.2, 0.8};
    fleet.first().load_operations = {drop("a")};
    auto& requested = fleet.first().load_operations.front().load;
    requested.dimensions = Dimensions{1.2, 0.8, 1.5};
    CHECK(fleet.candidates().candidates.size() == 1);
    SECTION("known height conflicts") {
        onboard.dimensions->height_m = 1.;
        fleet.expect_excluded(Reason::LoadMismatch);
    }
    SECTION("the combined height exceeds the profile") {
        fleet.profile().dimensions = Dimensions{1.2, 0.8, 1.};
        fleet.expect_excluded(Reason::LoadDimensions);
    }
}

TEST_CASE("The first approach must allow the later drop without moving the load between slots", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    fleet.profile().positions = {"front"};
    fleet.profile().max_height_m = 0.5;
    auto rear = fleet.profile();
    rear.positions = {"rear"};
    rear.max_height_m = 1.0;
    rear.min_height_m = 0.6;
    fleet.robot().capabilities.load_profiles.push_back(rear);
    fleet.first().load_operations = {pick("a")};
    fleet.station().transfer_height_m = 0.4;
    StationRequirements high;
    high.transfer_height_m = 0.8;
    fleet.first().arrivals.push_back({"B", high});
    fleet.delivery().load_operations = {drop("a")};
    fleet.delivery().arrivals.front().station = high;

    CHECK(fleet.candidates().candidates == std::vector<Candidate>{{"M1", "R1", "source", "B"}});
    fleet.delivery().arrivals.push_back({"E", fleet.station()});
    const auto result = fleet.candidates();
    CHECK(result.candidates.size() == 2);
    std::ranges::reverse(fleet.first().arrivals);
    std::ranges::reverse(fleet.delivery().arrivals);
    CHECK(fleet.candidates().candidates == result.candidates);
}

TEST_CASE("All operations of one step must be possible at one physical arrival", "[cargo]") {
    Carrier fleet;
    fleet.robot().capabilities.load_positions.push_back("rear");
    fleet.first().load_operations = {pick("a"), pick("b")};
    fleet.first().load_operations.back().load.load_type = "crate";
    fleet.station().allowed_load_types = {"EPAL"};
    fleet.robot().capabilities.load_profiles.emplace_back().load_type = "crate";
    StationRequirements other;
    other.allowed_load_types = {"crate"};
    fleet.first().arrivals.push_back({"B", other});
    fleet.expect_excluded(Reason::UnsupportedLoadType);
}

TEST_CASE("Three load positions agree with exhaustive allocation for every nonempty profile mask", "[cargo]") {
    Carrier fleet;
    auto& robot = fleet.robot().capabilities;
    robot.load_positions = {"F", "M", "R"};
    robot.load_profiles.resize(3);
    for (const auto& type : {"box", "pallet", "crate"}) {
        auto operation = pick(type);
        operation.load.load_type = type;
        fleet.first().load_operations.push_back(operation);
    }

    for (unsigned box = 1; box <= 7; ++box) {
        for (unsigned pallet = 1; pallet <= 7; ++pallet) {
            for (unsigned crate = 1; crate <= 7; ++crate) {
                CAPTURE(box, pallet, crate);
                const std::array masks{box, pallet, crate};
                for (std::size_t i = 0; i < masks.size(); ++i) {
                    auto& profile = robot.load_profiles[i];
                    profile.load_type = fleet.first().load_operations[i].load.load_type;
                    profile.positions.clear();
                    for (std::size_t slot = 0; slot < 3; ++slot)
                        if (masks[i] & (1u << slot)) profile.positions.push_back(robot.load_positions[slot]);
                }

                std::array placement{1u, 2u, 4u};
                bool possible = false;
                do {
                    if ((box & placement[0]) && (pallet & placement[1]) && (crate & placement[2]))
                        possible = true;
                } while (std::ranges::next_permutation(placement).found);
                CHECK(!fleet.candidates().candidates.empty() == possible);
            }
        }
    }
}

} // namespace
