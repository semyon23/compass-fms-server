#include "include/vda/OrderManager.hpp"

#include <catch2/catch_test_macros.hpp>
#include <numbers>

TEST_CASE("simulator: a new order checks the reported pose against the first node only", "[simulator-order-release]") {
    using namespace vda5050;
    State state;
    state.operating_mode = OperatingMode::Automatic;
    state.last_node_id = "A";
    state.mobile_robot_position = MobileRobotPosition{.x = .30, .map_id = "map_1", .localized = true};
    Order accepted;
    OrderManager manager(state, accepted, .02);
    Order incoming;
    incoming.header.timestamp = make_timestamp();
    incoming.header.manufacturer = "ktc";
    incoming.header.serial_number = "amr901";
    incoming.order_id = "new";
    incoming.nodes = {
        {.node_id = "A", .sequence_id = 0, .released = true, .node_position = NodePosition{.map_id = "map_1"}},
        {.node_id = "B", .sequence_id = 2, .released = true, .node_position = NodePosition{.x = 2., .map_id = "map_1"}},
    };
    incoming.edges = {{.edge_id = "ab", .sequence_id = 1, .released = true}};
    auto& tolerance = incoming.nodes.front().node_position->allowed_deviation_xy;
    tolerance = AllowedDeviationXY{.30, .30, 0.};
    auto& pose = *state.mobile_robot_position;
    bool accept = false;
    SECTION("inclusive boundary") { accept = true; }
    SECTION("outside the circle despite matching lastNodeId") { pose.y = .001; }
    SECTION("smaller configured radius") { tolerance = AllowedDeviationXY{.20, .20, 0.}; }
    SECTION("short axis of a rotated ellipse") { tolerance = AllowedDeviationXY{.30, .05, std::numbers::pi / 2.}; }
    SECTION("missing tolerance uses drive accuracy") { tolerance.reset(); pose.x = .015; accept = true; }
    SECTION("no implicit half metre") { tolerance.reset(); }
    SECTION("explicit zero") { tolerance = AllowedDeviationXY{}; pose.x = .0005; }
    SECTION("wrong map") { pose.map_id = "other"; }
    SECTION("unlocalized") { pose.localized = false; }
    const double x = pose.x;
    manager.update(json(incoming).dump());
    CHECK(state.mobile_robot_position->x == x);
    if (accept) {
        CHECK(state.order_id == incoming.order_id);
        CHECK(state.errors.empty());
    } else {
        CHECK(state.order_id.empty());
        REQUIRE(state.errors.size() == 1);
        CHECK(state.errors.front().error_type == error_type::kStartNodeOutOfRange);
    }
}

TEST_CASE("simulator: rejects a released node behind a closed edge", "[simulator-order-release]") {
    vda5050::State state;
    state.operating_mode = vda5050::OperatingMode::Automatic;
    state.mobile_robot_position = vda5050::MobileRobotPosition{
        .map_id = "map_1", .localized = true
    };
    vda5050::Order accepted;
    OrderManager manager(state, accepted, .02);

    vda5050::Order incoming;
    incoming.header.timestamp = vda5050::make_timestamp();
    incoming.header.manufacturer = "ktc";
    incoming.header.serial_number = "amr901";
    incoming.order_id = "a-to-b";
    incoming.nodes = {
        {.node_id = "A", .sequence_id = 0, .released = true,
         .node_position = vda5050::NodePosition{.map_id = "map_1"}},
        {.node_id = "B", .sequence_id = 2, .released = true,
         .node_position = vda5050::NodePosition{.x = 1.0, .map_id = "map_1"}},
    };
    incoming.edges = {{.edge_id = "A-B", .sequence_id = 1, .released = false}};

    SECTION("a new order with the inconsistent flags is rejected") {
        manager.update(vda5050::json(incoming).dump());
        CHECK(state.order_id.empty());
        CHECK(state.node_states.empty());
    }

    SECTION("a rejected update leaves the original horizon in place") {
        // Корректный заказ разрешает только A. Ребро A–B и узел B пока в horizon.
        incoming.nodes.back().released = false;
        manager.update(vda5050::json(incoming).dump());
        REQUIRE(state.order_id == incoming.order_id);
        REQUIRE(state.errors.empty());

        incoming.order_update_id = 1;
        incoming.nodes.back().released = true;
        manager.update(vda5050::json(incoming).dump());
        CHECK(state.order_update_id == 0);
        REQUIRE(state.node_states.size() == 1);
        CHECK(state.node_states.front().node_id == "B");
        CHECK_FALSE(state.node_states.front().released);
    }

    REQUIRE(state.errors.size() == 1);
    CHECK(state.errors.front().error_type == vda5050::error_type::kValidationFailure);
    CHECK(state.errors.front().error_level == vda5050::ErrorLevel::Warning);

    // После исправления флагов тот же заказ или update принимается.
    incoming.edges.front().released = true;
    manager.update(vda5050::json(incoming).dump());
    CHECK(state.order_id == incoming.order_id);
    CHECK(state.order_update_id == incoming.order_update_id);
    CHECK(state.errors.empty());
    REQUIRE(state.node_states.size() == 1);
    CHECK(state.node_states.front().released);
}
