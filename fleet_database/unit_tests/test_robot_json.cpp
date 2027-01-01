#include "api_json.hpp"

#include <catch2/catch_test_macros.hpp>

TEST_CASE("Robot REST preserves inventory evidence and the registration that supplied it") {
    fms::database::v1::RobotRecord robot;
    robot.mutable_spec()->set_registration_id("new");
    auto* status = robot.mutable_status();
    status->set_registration_id("old");
    CHECK(robot_json(robot).at("status").is_null());
    status->set_registration_id("new");
    CHECK(robot_json(robot).at("status").at("loadsObserved") == false);
    status->set_loads_observed(true);
    status->set_factsheet_revision(22);
    const auto empty = robot_json(robot).at("status");
    CHECK(empty.at("loadsObserved") == true);
    CHECK(empty.at("loads").empty());
    CHECK(empty.at("factsheetRevision") == "22");
    auto* cargo = status->add_loads();
    cargo->set_load_id("001");
    cargo->set_position("left");
    cargo->set_weight_kg(0.);
    status->add_loads();
    const auto loads = robot_json(robot).at("status").at("loads");
    CHECK(loads.at(0).at("loadId") == "001");
    CHECK(loads.at(0).at("loadPosition") == "left");
    CHECK(loads.at(0).at("massKg") == 0.);
    CHECK_FALSE(loads.at(1).contains("massKg"));
    CHECK_FALSE(loads.at(1).contains("loadPosition"));
}
