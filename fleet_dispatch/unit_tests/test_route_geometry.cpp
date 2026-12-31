#include "../include/OrderBuilder.hpp"

#include <catch2/catch_test_macros.hpp>
#include <limits>

namespace {

fms::v1::MoveStep turn() {
    fms::v1::MoveStep step;
    step.set_released_nodes(2);
    for (const auto* id : {"A", "B", "C"}) {
        auto* node = step.add_nodes();
        node->set_map_id("floor");
        node->set_node_id(id);
    }
    step.mutable_nodes(1)->set_x(2.);
    auto* goal = step.mutable_nodes(2);
    goal->set_x(4.);
    goal->set_y(2.);
    goal->set_allowed_deviation_xy(.15);
    goal->set_deviation_minor_axis(.08);
    goal->set_deviation_angle(.25);
    step.add_edges()->set_edge_id("ab");
    auto* edge = step.add_edges();
    edge->set_edge_id("bc");
    auto* point = edge->add_shape();
    point->set_x(4.);
    point->set_y(0.);
    edge->set_maximum_speed(.6);
    edge->set_maximum_rotation_speed(.5);
    edge->set_maximum_mobile_robot_height(2.);
    edge->set_minimum_load_handling_device_height(.1);
    edge->set_orientation(.5);
    edge->set_orientation_type(fms::v1::ORIENTATION_TYPE_GLOBAL);
    edge->set_reach_orientation_before_entering(true);
    edge->mutable_corridor()->set_left_width(.4);
    edge->mutable_corridor()->set_right_width(.3);
    edge->mutable_corridor()->set_contour(true);
    return step;
}

TEST_CASE("Dispatch preserves the planned turn, corridor and tolerance across the stitch node") {
    auto step = turn();
    REQUIRE(validate_move_step(step).empty());
    const auto initial = build_move_order("M-s0", step);
    CHECK_FALSE(initial.edges.at(0).trajectory);
    CHECK_FALSE(initial.edges.at(1).released);
    step.set_released_nodes(3);
    const auto update = build_move_update("M-s0", 1, step, 2);
    REQUIRE(update.edges.size() == 1);
    REQUIRE(update.nodes.size() == 2);
    CHECK(update.nodes.front().sequence_id == 2);
    CHECK(update.nodes.front().node_id == "B");
    const auto& edge = update.edges.front();
    CHECK(edge.sequence_id == 3);
    CHECK(edge.released);
    CHECK(edge.maximum_speed == .6);
    CHECK(edge.maximum_rotation_speed == .5);
    CHECK(edge.maximum_mobile_robot_height == 2.);
    CHECK(edge.minimum_load_handling_device_height == .1);
    CHECK(edge.reach_orientation_before_entering == true);
    CHECK(edge.orientation_type == vda5050::OrientationType::Global);
    REQUIRE(edge.corridor);
    CHECK(edge.corridor->left_width == .4);
    CHECK(edge.corridor->right_width == .3);
    CHECK(edge.corridor->corridor_reference_point == vda5050::CorridorReferencePoint::Contour);
    REQUIRE(edge.trajectory);
    REQUIRE(initial.edges.at(1).trajectory);
    CHECK(vda5050::json(*edge.trajectory) == vda5050::json(*initial.edges.at(1).trajectory));
    CHECK(edge.trajectory->degree == 1);
    REQUIRE(edge.trajectory->knot_vector);
    CHECK(*edge.trajectory->knot_vector == std::vector<double>{0., 0., .5, 1., 1.});
    const auto& points = edge.trajectory->control_points;
    REQUIRE(points.size() == 3);
    CHECK(points.front().x == 2.);
    CHECK(points[1].x == 4.);
    CHECK(points[1].y == 0.);
    CHECK(points.back().y == 2.);
    const auto& tolerance = update.nodes.back().node_position->allowed_deviation_xy;
    REQUIRE(tolerance);
    CHECK(tolerance->a == .15);
    CHECK(tolerance->b == .08);
    CHECK(tolerance->theta == .25);
}

TEST_CASE("Dispatch rejects impossible geometry before building a movement order") {
    auto step = turn();
    SECTION("partial ellipse") { step.mutable_nodes(2)->clear_allowed_deviation_xy(); }
    SECTION("negative corridor") { step.mutable_edges(1)->mutable_corridor()->set_left_width(-.2); }
    SECTION("non-finite polyline") {
        step.mutable_edges(1)->mutable_shape(0)->set_y(std::numeric_limits<double>::quiet_NaN());
    }
    CHECK_FALSE(validate_move_step(step).empty());
}

} // namespace
