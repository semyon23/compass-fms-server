#include "../support/AdmissionFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

NetworkDefinition bend(int count) {
    NetworkDefinition map;
    map.nodes.push_back({"A", {0, 0}});
    for (int i = 1; i <= count; ++i) {
        const double angle = quarter_turn_rad * i / (count + 1);
        map.nodes.push_back(transit("T" + std::to_string(i), {5 * std::sin(angle), 5 - 5 * std::cos(angle)}));
    }
    map.nodes.push_back({"B", {5, 5}});
    map.nodes.push_back({"C", {5, 8}});
    for (std::size_t i = 1; i < map.nodes.size(); ++i) {
        map.edges.push_back({std::to_string(i), map.nodes[i - 1].id, map.nodes[i].id});
    }
    return map;
}

TEST_CASE("A sampled curve has the same physical stop for 7, 20 and 49 transit points", "[admission]") {
    for (const int count : {7, 20, 49}) {
        CAPTURE(count);
        MotionFixture fleet(bend(count), 0);
        const auto size = fleet.execution().edges.size();
        const auto free = choice(fleet);
        CHECK(free.base_end == size);
        CHECK(free.required.size() == size * 2);
        CHECK(free.edges == fleet.execution().edges);
        REQUIRE_FALSE(free.required.empty());
        CHECK(uses(free.required.back(), NodeUse{"C"}));
        const auto short_command = choice(fleet, "R1", {size - 2});
        CHECK(short_command.base_end == 0);
        CHECK(short_command.reason == FlowReason::CommandLimit);
        CHECK(short_command.required.empty());
        CHECK(choice(fleet, "R1", {size - 1}).base_end == size - 1);
        fleet.context().first_blocked_edge = size - 2;
        CHECK(choice(fleet).base_end == 0);
    }
}

TEST_CASE("A load extending into the crossing requires the entire exit manoeuvre", "[admission]") {
    MotionFixture fleet(timed_path(), 0);
    fleet.snapshot.conflict_zones["crossing"] = rectangle(4, -1, 4.5, 1);
    CHECK(choice(fleet, "R1", {1}).base_end == 1);
    fleet.robot().geometry = loaded_robot();
    CHECK(choice(fleet, "R1", {1}).base_end == 0);
    CHECK(choice(fleet, "R1", {2}).base_end == 2);
    fleet.context().first_blocked_edge = 1;
    CHECK(choice(fleet).required.empty());
}

TEST_CASE("A fresh pose can open B before the leader reaches C", "[admission][following]") {
    FlowFixture fleet;
    fleet.route("R1", 1, 2);
    fleet.route("R2", 0, 1, 0);
    fleet.robot().geometry = loaded_robot();
    fleet.accept();
    fleet.tick(5s);
    fleet.on_edge(0, {4., 0}, 0.5);
    const auto waiting = choice(fleet, "R2");
    CHECK(waiting.base_end == 0);
    CHECK(waiting.blocker == "R1");
    CHECK(waiting.required.empty());

    fleet.accept();
    fleet.tick(5500ms);
    fleet.on_edge(0, {4.5, 0}, 0.5);
    const auto released = choice(fleet, "R2");
    REQUIRE(released.base_end == 1);
    REQUIRE(released.required.size() == 2);
    CHECK(uses(released.required.back(), NodeUse{"B"}));
    CHECK(fleet.sample().node_id == "B");
    CHECK(fleet.sample().edge_id == "BC");
}

TEST_CASE("A forecast or an unusable pose cannot release B or the way through it", "[admission][following]") {
    FlowFixture fleet;
    fleet.route("R1", 1, 2);
    fleet.route("R2", 0, 3, 0);
    fleet.accept();
    fleet.tick(12s);
    const auto fresh = fleet.sample();
    fleet.on_edge(0, {5., 0}, 0.5);
    SECTION("missing State") { fleet.execution().observation.reset(); }
    SECTION("no edge position") { fleet.sample().position.reset(); }
    SECTION("stale position") { fleet.sample().observed_at = 11s; }
    SECTION("lost localization") { fleet.sample().localized = false; }
    SECTION("disconnected") { fleet.sample().connected = false; }
    SECTION("repeated sequence") { --fleet.sample().sequence; }
    const bool lost_connection = fleet.execution().observation && !fleet.sample().connected;
    const auto held = choice(fleet, "R2");
    CHECK(held.base_end == 0);
    CHECK(held.required.empty());
    fleet.accept();
    fleet.execution().observation = fresh;
    fleet.tick(13s);
    fleet.at_node(1);
    if (lost_connection) {
        CHECK(choice(fleet, "R2").base_end == 0);
        const auto loss = fleet.state.connection_losses.at("R1");
        fleet.snapshot.reconnections["R1"] = {loss.snapshot, fleet.sample().sequence};
    }
    CHECK(choice(fleet, "R2").base_end == 1);
}

TEST_CASE("Losing exact coordinates at C cannot create clearance behind a pallet", "[admission][following]") {
    auto map = corridor();
    // At nominal C the pallet clears R2 by 1 cm. The accepted pose may differ by 2 cm.
    map.nodes[2].position.x = 4.16;
    FlowFixture fleet(map);
    fleet.route("R1", 1, 2);
    fleet.route("R2", 0, 1, 0);
    fleet.at_node(1);
    fleet.robot().geometry = loaded_robot();
    fleet.sample().position = Point{4.145, 0};
    REQUIRE(choice(fleet, "R2").base_end == 0);
    fleet.accept();
    fleet.tick(4100ms);
    fleet.sample().position.reset();
    CHECK(choice(fleet, "R2").base_end == 0);
    fleet.accept();
    fleet.tick(4200ms);
    fleet.sample().position = Point{4.16, 0};
    // An exact leader position leaves only 1 cm for a follower allowed to stop 2 cm beyond B.
    const auto held = choice(fleet, "R2");
    CHECK(held.base_end == 0);
    CHECK(held.blocker == "R1");
    fleet.accept();
    fleet.tick(4300ms);
    fleet.sample().position = Point{4.175, 0};
    CHECK(choice(fleet, "R2").base_end == 1);
}

TEST_CASE("Node and execution tolerances bound the same missing position", "[admission][following]") {
    const auto base_with_tolerance = [](double node_radius, double follower_radius) {
        auto map = corridor();
        map.nodes[2].position.x = 4.18;
        map.nodes[2].position_tolerance = PositionTolerance{node_radius, 0.01, 0.};
        FlowFixture fleet(map);
        fleet.route("R1", 1, 2);
        fleet.route("R2", 0, 1, 0);
        fleet.snapshot.executions.at(1).position_tolerance_m = follower_radius;
        fleet.at_node(1);
        fleet.robot().geometry = loaded_robot();
        return choice(fleet, "R2").base_end;
    };
    // The leader consumes max(node radius, 2 cm) of the nominal 3 cm gap.
    CHECK(base_with_tolerance(.04, 0.) == 0);
    CHECK(base_with_tolerance(.02, 0.) == 1);
    // The follower's own arrival range consumes the remaining space independently.
    CHECK(base_with_tolerance(.02, .02) == 0);
    CHECK(base_with_tolerance(.02, .005) == 1);
}

TEST_CASE("The last eligible stop before an obstacle wins without shortening the old base", "[admission]") {
    MotionFixture fleet;
    fleet.context().first_blocked_edge = 2;
    const auto plan = choice(fleet);
    CHECK(plan.previous_end == 1);
    CHECK(plan.base_end == 2);
    CHECK(plan.speed_limits_mps == std::vector<double>{0.5});
    CHECK(plan.decision == Decision::Extend);
    CHECK(plan.arrival_at == 15s);
    fleet.context().no_stop_areas.push_back(rectangle(7, -1, 9, 1));
    CHECK(choice(fleet).decision == Decision::Wait);
    CHECK(choice(fleet).base_end == 1);
}

TEST_CASE("A forbidden stop may be crossed in a continuous grant", "[admission]") {
    MotionFixture fleet;
    fleet.context().no_stop_areas.push_back(rectangle(7, -1, 9, 1));
    CHECK(choice(fleet, "R1", {1}).base_end == 1);
    CHECK(choice(fleet).base_end == 3);
    fleet.execution().operations.push_back({"lift", 2});
    CHECK(choice(fleet).base_end == 1);
}

TEST_CASE("The command limit only counts new edges and never releases a partial transition", "[admission]") {
    MotionFixture fleet;
    CHECK(choice(fleet, "R1", {0}).base_end == 1);
    CHECK(choice(fleet, "R1", {1}).base_end == 2);
    CHECK(choice(fleet, "R1", {2}).base_end == 3);
    CHECK(choice(fleet, "R1", {std::numeric_limits<std::size_t>::max()}).base_end == 3);
}

TEST_CASE("Issued limits still govern progress on the locked prefix", "[admission]") {
    MotionFixture fleet;
    fleet.execution().issued_speed_limits_mps = {0.5};
    fleet.on_edge(0, {1, 0}, 0.4);
    const auto plan = choice(fleet);
    CHECK(plan.arrival_at == 22s);
    CHECK(plan.distance_m == 11);
    CHECK(plan.speed_limits_mps == std::vector<double>{0.5, 1.});
    CHECK(plan.review_at == 4500ms);
}

TEST_CASE("The next review uses the selected stop and the age of the same observation", "[admission]") {
    MotionFixture fleet;
    fleet.execution().max_observation_age = 60s;
    const auto plan = choice(fleet);
    REQUIRE(plan.review_at);
    CHECK(*plan.review_at > *fleet.assess().review_at);
    CHECK(*plan.review_at == 16s);
    fleet.execution().max_observation_age = 500ms;
    CHECK(choice(fleet).review_at == 4500ms);
}

TEST_CASE("An unsafe issued stop is a distinct Control incident", "[admission]") {
    MotionFixture fleet;
    SECTION("conflict zone") { fleet.snapshot.conflict_zones["gate"] = rectangle(4, -1, 6, 1); }
    SECTION("blocked prefix") { fleet.context().first_blocked_edge = 0; }
    SECTION("obstructed return") { fleet.context().required_exits.push_back(location(5).area); }
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::Blocked);
    CHECK(plan.reason == FlowReason::UnsafeBase);
    CHECK(plan.base_end == plan.previous_end);
    CHECK(plan.edges == fleet.execution().edges);
    CHECK(plan.review_at == fleet.snapshot.now);
    CHECK(plan.required.empty());
}

TEST_CASE("Uncertain motion never supplies an extension", "[admission]") {
    MotionFixture fleet;
    SECTION("no surroundings") { fleet.execution().surroundings.reset(); }
    SECTION("no observation") { fleet.execution().observation.reset(); }
    SECTION("no localization") { fleet.sample().localized = false; }
    SECTION("stale") { fleet.snapshot.now += 501ms; }
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::InsufficientData);
    CHECK(plan.required.empty());
    CHECK(plan.base_end == 1);
}

TEST_CASE("A pending command survives a missing response without duplicate rights", "[admission]") {
    MotionFixture fleet;
    fleet.execution().pending_extension = PendingExtension{"sent", 3};
    fleet.accept();
    fleet.execution().pending_extension.reset();
    const auto result = select_base(fleet);
    const auto& plan = result.plans.at(0);
    CHECK(plan.decision == Decision::Wait);
    CHECK(plan.reason == FlowReason::PendingCommand);
    CHECK(plan.base_end == 1);
    CHECK(plan.required.empty());
    CHECK(result.reservations.robots.at("R1").route->pending->command_id == "sent");
}

TEST_CASE("The first unfinished operation always bounds a command", "[admission]") {
    MotionFixture fleet;
    fleet.execution().operations.push_back({"pickup", 2});
    CHECK(choice(fleet).base_end == 2);
    fleet.execution().base_end = 2;
    CHECK(choice(fleet).base_end == 2);
    CHECK(choice(fleet).required.empty());
}

TEST_CASE("An intermediate stop keeps absolute indices and a station-specific commitment", "[admission]") {
    auto map = timed_path();
    map.stations.push_back({"load", StationKind::Loading, {8, 2}, {"C"}});
    MotionFixture fleet(map);
    fleet.execution().station_visits.emplace(2, "load");
    const auto plan = choice(fleet);
    REQUIRE(plan.required.size() == 4);
    CHECK(plan.required[1].visit == 2);
    CHECK(uses(plan.required[1], StationUse{"load"}));
}

TEST_CASE("A complete base at the goal is kept without a duplicate package", "[admission]") {
    MotionFixture fleet(timed_path(), 3);
    const auto plan = choice(fleet);
    CHECK(plan.decision == Decision::Keep);
    CHECK(plan.base_end == 3);
    CHECK(plan.required.empty());
    CHECK(plan.speed_limits_mps.empty());
}

TEST_CASE("A partial response in a convoy leaves all 32 combinations safe", "[admission]") {
    FlowFixture fleet;
    fleet.chain(5);
    for (int i = 0; i < 5; ++i) fleet.moving(i, 25. - 6 * i, 0.6);
    const auto initial = select_base(fleet);
    REQUIRE(initial.plans.size() == 5);
    for (const auto& plan : initial.plans) REQUIRE(plan.base_end == 2);
    fleet.accept();
    for (unsigned mask = 0; mask < 32; ++mask) {
        CAPTURE(mask);
        auto partial = fleet;
        partial.tick(4100ms);
        std::vector<SpaceRequest> rights;
        for (std::size_t i = 0; i < initial.plans.size(); ++i) {
            if (!(mask & (1U << i))) continue;
            const auto& plan = initial.plans[i];
            auto& execution = partial.snapshot.executions[i];
            REQUIRE(plan.robot_id == execution.id.robot_id);
            execution.base_end = plan.base_end;
            for (const auto& space : plan.required) rights.push_back({plan.robot_id, space});
        }
        CHECK_FALSE(initial.reservations.check_batch(rights));
        const auto checked = select_base(partial);
        for (const auto& motion : checked.motion) CHECK_FALSE(motion.base_needs_review);
        for (const auto& plan : checked.plans) {
            CHECK(plan.base_end >= plan.previous_end);
            CHECK(plan.decision != Decision::Blocked);
        }
    }
}

} // namespace
} // namespace traffic_planning_core::test
