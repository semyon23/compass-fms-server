#include "mission_planning_core/Compatibility.hpp"

#include <catch2/catch_test_macros.hpp>

#include <limits>

namespace {

using namespace mission_planning_core;

TEST_CASE("A mission without a mass skips even a known limit and reports the omission", "[mass]") {
    const Load pallet;
    CHECK(pallet.check_mass(800.0) == MassCheck::MissingMass);
    CHECK(pallet.check_mass(std::nullopt) == MassCheck::MissingMass);
}

TEST_CASE("Zero kilograms and a zero limit are explicit values", "[mass]") {
    Load load;
    load.mass_kg = 0.0;
    CHECK(load.check_mass(0.0) == MassCheck::WithinLimit);
    load.mass_kg = 0.1;
    CHECK(load.check_mass(0.0) == MassCheck::ExceedsLimit);
}

TEST_CASE("An absent load profile limit leaves the known robot limit in force", "[mass]") {
    RobotCapabilities robot;
    robot.max_load_mass_kg = 1000;
    LoadProfile pallet;
    pallet.load_type = "EPAL";
    Load load;
    load.load_type = pallet.load_type;
    load.mass_kg = 1100;
    CHECK(load.check_mass(pallet.max_mass_kg) == MassCheck::NoLimit);
    CHECK(load.check_mass(robot.max_load_mass_kg) == MassCheck::ExceedsLimit);

    load.mass_kg = 900;
    pallet.max_mass_kg = 800;
    CHECK(load.check_mass(robot.max_load_mass_kg) == MassCheck::WithinLimit);
    CHECK(load.check_mass(pallet.max_mass_kg) == MassCheck::ExceedsLimit);
}

TEST_CASE("The exact mass limit is allowed", "[mass]") {
    Load load;
    load.mass_kg = 850;
    CHECK(load.check_mass(850) == MassCheck::WithinLimit);
}

TEST_CASE("Invalid mass data cannot act as an omitted value", "[mass]") {
    Load load;
    for (double bad : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()}) {
        load.mass_kg = bad;
        CHECK(load.check_mass(std::nullopt) == MassCheck::InvalidValue);
        load.mass_kg = 200;
        CHECK(load.check_mass(bad) == MassCheck::InvalidValue);
    }
}

} // namespace
