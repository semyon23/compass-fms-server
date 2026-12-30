#include "../support/GeometryFixture.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>

namespace traffic_planning_core::test {
namespace {

using Catch::Approx;

TEST_CASE("A displaced body keeps unequal front rear and lateral overhangs", "[geometry]") {
    auto profile = vehicle();
    profile.body = {rectangle(-0.25, -0.4, 0.75, 0.1)};
    const auto body = make_footprint(profile, empty_robot()).value();
    const auto area = occupy(body, {{1, 2}, quarter_turn_rad}).value();
    CHECK(area.project(0).minimum == Approx(0.9));
    CHECK(area.project(0).maximum == Approx(1.4));
    CHECK(area.project(quarter_turn_rad).minimum == Approx(1.75));
    CHECK(area.project(quarter_turn_rad).maximum == Approx(2.75));
}

TEST_CASE("A pallet still occupies 15 cm after the body clears the boundary", "[geometry][tail]") {
    const auto bare = make_footprint(vehicle(), empty_robot()).value();
    const auto loaded = make_footprint(vehicle(), loaded_robot()).value();
    const auto zone = rectangle(-2, -2, 0, 2);
    const Pose pose{{0.6, 0}, 0};
    CHECK_FALSE(occupy(bare, pose)->touches(zone));
    const auto area = occupy(loaded, pose).value();
    CHECK(area.project(0).minimum == Approx(-0.15));
    CHECK(area.touches(zone));
    CHECK(occupy(loaded, {{0.75, 0}, 0})->touches(zone));
    CHECK_FALSE(occupy(loaded, {{0.751, 0}, 0})->touches(zone));
}

TEST_CASE("Pallet corner crosses the boundary only during a 90 degree turn", "[geometry][rotation]") {
    const auto loaded = make_footprint(vehicle(), loaded_robot()).value();
    CHECK(loaded.radius_m() == Approx(0.85));
    const Point center{0.8, 0};
    const auto zone = rectangle(-2, -2, 0, 2);
    CHECK_FALSE(occupy(loaded, {center, 0})->touches(zone));
    CHECK_FALSE(occupy(loaded, {center, quarter_turn_rad})->touches(zone));
    const auto turn = sweep(loaded, {{center, 0}, center, quarter_turn_rad}).value();
    CHECK(turn.touches(zone));
    CHECK(turn.project(0).minimum == Approx(-0.05).margin(0.001));
}

TEST_CASE("Offsets and angles of multiple loads use the robot frame", "[geometry][load]") {
    auto state = loaded_robot();
    state.loads->push_back({rectangle(-0.7, -0.1, 0.7, 0.1), {{0.6, 0.2}, quarter_turn_rad}, 1.8});
    const auto shape = make_footprint(vehicle(), state).value();
    const auto area = occupy(shape, {{0, 0}, 0}).value();
    CHECK(shape.physical().size() == 3);
    CHECK(shape.height_m() == 1.8);
    CHECK(area.project(0).maximum == Approx(0.7));
    CHECK(area.project(quarter_turn_rad).maximum == Approx(0.9));
    CHECK(area.project(0).minimum == Approx(-0.75));
}

TEST_CASE("Unknown loads require a verified bound and an empty list selects the bare body", "[geometry][load]") {
    auto profile = vehicle();
    GeometryState unknown{"fork", 0.};
    CHECK(make_footprint(profile, unknown) == std::unexpected(GeometryError::UnknownLoad));
    profile.possible_loads = {pallet()};
    CHECK(make_footprint(profile, unknown)->radius_m() == Approx(0.85));
    CHECK(make_footprint(profile, empty_robot())->radius_m() == Approx(0.5));
}

TEST_CASE("A pending pick or drop preserves the whole previous and expected envelope", "[geometry][load]") {
    auto state = empty_robot();
    state.pending_loads.push_back(pallet());
    CHECK(make_footprint(vehicle(), state)->radius_m() == Approx(0.85));
    state.pending_loads.clear();
    CHECK(make_footprint(vehicle(), state)->radius_m() == Approx(0.5));
}

TEST_CASE("Safety margins expand once without modifying the physical polygon", "[geometry][margin]") {
    auto profile = vehicle();
    profile.margins = {0.01, std::numbers::pi / 3, 0.02, 0.03};
    const auto body = make_footprint(profile, empty_robot()).value();
    CHECK(body.padding_m() == Approx(0.56));
    CHECK(body.physical() == profile.body);
    const auto area = occupy(body, {{0, 0}, 0}).value();
    CHECK(area.project(0).maximum == Approx(0.96));
    CHECK(area.overlaps(occupy(body, {{1.919, 0}, 0}).value()));
    CHECK_FALSE(area.overlaps(occupy(body, {{1.921, 0}, 0}).value()));
}

TEST_CASE("Overlapping bounding circles do not close a free gap between rectangles", "[geometry]") {
    const auto body = make_footprint(vehicle(), empty_robot()).value();
    const auto a = sweep(body, {{{0, 0}, 0}, {8, 0}, 0}).value();
    const auto b = sweep(body, {{{0, 0.61}, 0}, {8, 0.61}, 0}).value();
    CHECK_FALSE(a.overlaps(b));
    CHECK_FALSE(b.overlaps(a));
    CHECK(a.overlaps(sweep(body, {{{0, 0.6}, 0}, {8, 0.6}, 0}).value()));
}

TEST_CASE("Separate body parts and concave contours preserve cutouts", "[geometry]") {
    auto profile = vehicle();
    SECTION("separate parts") {
        profile.body = {rectangle(0, -1, 2, -0.3), rectangle(0, 0.3, 2, 1)};
    }
    SECTION("fork cutout") {
        profile.body = {{{0, -1}, {2, -1}, {2, -0.3}, {0.3, -0.3}, {0.3, 0.3}, {2, 0.3}, {2, 1}, {0, 1}}};
    }
    const auto body = make_footprint(profile, empty_robot()).value();
    const auto area = sweep(body, {{{0, 0}, 0}, {0.1, 0}, 0}).value();
    CHECK_FALSE(area.touches(rectangle(1, -0.2, 1.1, 0.2)));
    CHECK(area.touches(rectangle(1, 0.4, 1.1, 0.5)));
}

TEST_CASE("Every intermediate pallet corner remains inside a translating rotating sweep", "[geometry][sweep]") {
    const auto body = make_footprint(vehicle(), loaded_robot()).value();
    for (double angle : {quarter_turn_rad, -quarter_turn_rad, 2 * std::numbers::pi}) {
        const auto area = sweep(body, {{{0, 0}, 0}, {3, -1}, angle}).value();
        for (int i = 0; i <= 137; ++i) {
            const auto t = double(i) / 137;
            const auto x = 3 * t - 0.75 * std::cos(t * angle) - 0.4 * std::sin(t * angle);
            const auto y = -t - 0.75 * std::sin(t * angle) + 0.4 * std::cos(t * angle);
            CAPTURE(i, angle);
            CHECK(area.touches(rectangle(x - 1e-7, y - 1e-7, x + 1e-7, y + 1e-7)));
        }
    }
}

TEST_CASE("Invalid shapes margins poses and loads produce explicit errors", "[geometry][input]") {
    auto profile = vehicle();
    const auto invalid = std::numeric_limits<double>::quiet_NaN();
    SECTION("self intersection") { profile.body = {{{0, 0}, {1, 1}, {1, 0}, {0, 1}}}; }
    SECTION("negative uncertainty") { profile.margins.deviation_m = -0.1; }
    SECTION("unknown orientation") {
        auto state = empty_robot();
        state.heading_rad.reset();
        CHECK(make_footprint(profile, state) == std::unexpected(GeometryError::InvalidPose));
        return;
    }
    SECTION("bad load") {
        auto state = loaded_robot();
        state.loads->front().placement.position.y = invalid;
        CHECK(make_footprint(profile, state) == std::unexpected(GeometryError::InvalidLoad));
        return;
    }
    SECTION("bad motion") {
        const auto body = make_footprint(profile, empty_robot()).value();
        CHECK_FALSE(sweep(body, {{{0, 0}, 0}, {1, 0}, invalid}));
        CHECK_FALSE(occupy(body, {{invalid, 0}, 0}));
        return;
    }
    CHECK_FALSE(valid_profile(profile));
}

TEST_CASE("Stop bounds include the displacement and padding of every contour", "[geometry][stop]") {
    const auto body = make_footprint(vehicle(), empty_robot()).value();
    const auto pose = Pose{{3., 1.}, 0.};
    const auto measured = occupy(body, pose).value();
    const auto protected_stop = measured.with_position_error(.2);
    CHECK(protected_stop == occupy(body, pose).value().with_position_error(.2));
    CHECK(measured.bounds_inside_square(pose.position, .51));
    CHECK_FALSE(protected_stop.bounds_inside_square(pose.position, .51));
    CHECK(protected_stop.bounds_inside_square(pose.position, .71));
    CHECK_FALSE(protected_stop.bounds_inside_square({3., .9}, .71));
    auto combined = measured;
    combined.append(occupy(body, {{3.25, 1.}, 0.}).value());
    CHECK_FALSE(combined.bounds_inside_square(pose.position, .71));
}

TEST_CASE("Stop padding keeps contact and resolves diagonal gaps by the actual contours", "[geometry][stop]") {
    auto profile = vehicle();
    profile.body = {rectangle(-.5, -.5, .5, .5)};
    const auto body = make_footprint(profile, empty_robot()).value();
    const auto stop = occupy(body, {{0., 0.}, 0.}).value().with_position_error(.125);
    const auto neighbour = [&](double x, double y) {
        return occupy(body, {{x, y}, 0.}).value();
    };
    CHECK(stop.overlaps(neighbour(1.125, 0.)));
    CHECK(neighbour(0., -1.125).overlaps(stop));
    CHECK_FALSE(stop.overlaps(neighbour(1.126, 0.)));
    CHECK(stop.overlaps(neighbour(1.0625, 1.0625)));
    CHECK_FALSE(stop.overlaps(neighbour(1.09375, 1.09375)));
}

} // namespace
} // namespace traffic_planning_core::test
