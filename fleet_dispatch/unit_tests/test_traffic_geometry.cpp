#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "../include/RobotStatusBuilder.hpp"

TEST_CASE("The traffic footprint covers the body and declared load offset", "[traffic-geometry]") {
    vda5050::Factsheet factsheet;
    CHECK_FALSE(traffic_body_radius(factsheet));

    factsheet.physical_parameters.length = 0.8;
    factsheet.physical_parameters.width = 0.6;
    REQUIRE(traffic_body_radius(factsheet));
    CHECK(*traffic_body_radius(factsheet) == Catch::Approx(0.5));

    // Полметра до центра груза и ещё полметра до его угла.
    vda5050::LoadSet load;
    load.bounding_box_reference = vda5050::BoundingBoxReference{0.3, 0.4};
    load.load_dimensions = vda5050::LoadDimensions{0.8, 0.6};
    factsheet.load_specification.load_sets = std::vector{load};
    REQUIRE(traffic_body_radius(factsheet));
    CHECK(*traffic_body_radius(factsheet) == Catch::Approx(1.0));

    vda5050::Envelope2d envelope;
    envelope.vertices = {{-1.1, 0}, {0, 0.5}, {0, -0.5}};
    factsheet.mobile_robot_geometry.envelopes2d = std::vector{envelope};
    REQUIRE(traffic_body_radius(factsheet));
    CHECK(*traffic_body_radius(factsheet) == Catch::Approx(1.1));
}

TEST_CASE("State can enlarge the traffic footprint until the load is gone", "[traffic-geometry]") {
    vda5050::State state;
    vda5050::Load load;
    load.bounding_box_reference = vda5050::BoundingBoxReference{0, -0.6};
    load.load_dimensions = vda5050::LoadDimensions{0.8, 0.6};
    state.loads = std::vector{load};
    fms::v1::RobotStatus status;
    status.set_traffic_body_radius(0.5);

    fill_status(state, status);
    CHECK(status.traffic_load_radius() == Catch::Approx(1.1));
    state.loads->clear();
    fill_status(state, status);
    CHECK(status.traffic_load_radius() == 0);
    CHECK(status.traffic_body_radius() == Catch::Approx(0.5));
}

TEST_CASE("Dispatch preserves the current load observation and clears superseded fields", "[traffic-geometry]") {
    vda5050::State state;
    fms::v1::RobotStatus status;
    fill_status(state, status);
    CHECK_FALSE(status.loads_observed());

    auto& load = state.loads.emplace().emplace_back();
    load.load_id = "pallet";
    load.load_type = "EPAL";
    load.load_position = "front";
    load.weight = 0.;
    load.load_dimensions = vda5050::LoadDimensions{1.2, 0.8, 1.};
    load.bounding_box_reference = vda5050::BoundingBoxReference{0.6, -0.1, 0.2, 0.};
    fill_status(state, status);
    REQUIRE(status.loads_observed());
    REQUIRE(status.loads_size() == 1);
    const auto& observed = status.loads(0);
    CHECK(observed.load_id() == "pallet");
    CHECK(observed.load_type() == "EPAL");
    CHECK(observed.position() == "front");
    CHECK(observed.has_weight_kg());
    CHECK(observed.weight_kg() == 0.);
    CHECK(observed.dimensions().length_m() == 1.2);
    CHECK(observed.dimensions().width_m() == 0.8);
    CHECK(observed.dimensions().height_m() == 1.);
    CHECK(observed.reference().x_m() == 0.6);
    CHECK(observed.reference().y_m() == -0.1);
    CHECK(observed.reference().z_m() == 0.2);
    CHECK(observed.reference().has_theta_rad());

    load.weight.reset();
    load.load_dimensions->height.reset();
    load.bounding_box_reference->theta.reset();
    fill_status(state, status);
    REQUIRE(status.loads_size() == 1);
    CHECK_FALSE(status.loads(0).has_weight_kg());
    CHECK_FALSE(status.loads(0).dimensions().has_height_m());
    CHECK_FALSE(status.loads(0).reference().has_theta_rad());

    state.loads->clear();
    fill_status(state, status);
    CHECK(status.loads_observed());
    CHECK(status.loads().empty());
    state.loads.reset();
    fill_status(state, status);
    CHECK_FALSE(status.loads_observed());
    CHECK(status.loads().empty());
}
