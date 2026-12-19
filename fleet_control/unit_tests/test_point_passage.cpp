#include <catch2/catch_test_macros.hpp>

#include "traffic/AssignmentTraffic.hpp"
#include "traffic/FixedRouteGate.hpp"
#include "traffic/PointPassage.hpp"

#include <array>

namespace {
using namespace traffic;

struct Layout {
    enum Node : std::uint32_t { Start, Left, Right, Stop, Wait, Bypass };
    enum Edge : std::uint32_t { Approach, Across, Back, Enter, Leave, AroundIn, AroundOut };

    Graph graph{.map_id = "test", .version = 1};
    std::array<TrafficOccupant, 2> robots{{
        {"drive", "test", "L", true, true, 0.55},
        {"park", "test", "P", true, false, 0.55},
    }};

    Layout() {
        // P повторяет зазор n073 на v10. Точка P принадлежит своей ветке.
        graph.nodes = {{"S", -3, 0}, {"L", 0, 0}, {"R", 10, 0},
                       {"P", 5, 0.069}, {"W", 5, 3}, {"D", 5, -4}};
        for (std::uint32_t node = 0; node < graph.nodes.size(); ++node)
            graph.node_index.emplace(graph.nodes[node].id, node);
        graph.edges = {{"SL", Start, Left, 3}, {"LR", Left, Right, 10}, {"RL", Right, Left, 10},
                       {"WP", Wait, Stop, 3}, {"PW", Stop, Wait, 3},
                       {"LD", Left, Bypass, 6.5}, {"DR", Bypass, Right, 6.5}};
    }

    ProtectedRoute origin(std::size_t robot, Node at) const {
        const auto& id = robots[robot].robot;
        return {id, id + "/0/s0", graph.map_id, graph.version, {at}, {}, 0};
    }
};

} // namespace

TEST_CASE("A body beside an edge can delay the next departure", "[departure-order][point-passage]") {
    Layout scene;
    const DepartureGeometry geometry{scene.graph, scene.robots};
    constexpr std::array<std::uint32_t, 2> crossing{Layout::Left, Layout::Right};
    constexpr std::array<std::uint32_t, 2> away{Layout::Stop, Layout::Wait};
    constexpr std::array<std::uint32_t, 2> toward{Layout::Wait, Layout::Stop};
    // P не принадлежит ребру L–R. Корпус в P перекрывает его.
    CHECK(geometry.clear_after("park", away, "drive", crossing) == 1);
    CHECK_FALSE(geometry.clear_after("park", toward, "drive", crossing));
    CHECK(geometry.clear_after("drive", crossing, "park", away) == 1);
    scene.robots[1].radius.reset();
    CHECK_FALSE(geometry.clear_after("park", away, "drive", crossing));
}

TEST_CASE("A parked body blocks both directions and leaves a free approach", "[point-passage]") {
    Layout scene;
    auto& [drive, park] = scene.robots;
    auto base = scene.origin(0, Layout::Start);
    drive.node = "S";
    auto wanted = base;
    wanted.nodes = {Layout::Start, Layout::Left, Layout::Right};
    wanted.edges = {Layout::Approach, Layout::Across};

    FixedRouteGate gate;
    const auto short_base = gate.plan_extension(scene.graph, scene.robots, std::span(&base, 1),
                                                wanted, [](auto) { return true; });
    REQUIRE(short_base.granted);
    CHECK(short_base.released_nodes == 2);
    CHECK(short_base.blocking_robot == park.robot);
    CHECK_FALSE(gate.check(scene.graph, scene.robots, std::span(&base, 1), wanted).granted);

    // Смена направления ребра оставляет пересечение в том же месте.
    drive.node = "R";
    base = scene.origin(0, Layout::Right);
    wanted = base;
    wanted.nodes.push_back(Layout::Left);
    wanted.edges.push_back(Layout::Back);
    CHECK_FALSE(gate.check(scene.graph, scene.robots, std::span(&base, 1), wanted).granted);
    park.node = "W";
    CHECK(gate.check(scene.graph, scene.robots, std::span(&base, 1), wanted).granted);
}

TEST_CASE("A released passage closes the point until the passer actually clears it", "[point-passage]") {
    Layout scene;
    auto& [drive, park] = scene.robots;
    park.node = "W";
    std::array bases{scene.origin(0, Layout::Left), scene.origin(1, Layout::Wait)};
    auto entry = bases[1];
    entry.nodes.push_back(Layout::Stop);
    entry.edges.push_back(Layout::Enter);

    const FixedRouteGate gate;
    // Пока ребро только в horizon, второй робот может въехать.
    REQUIRE(gate.check(scene.graph, scene.robots, bases, entry).granted);
    bases[0].nodes.push_back(Layout::Right);
    bases[0].edges.push_back(Layout::Across);
    const auto denied = gate.check(scene.graph, scene.robots, bases, entry);
    CHECK_FALSE(denied.granted);
    CHECK(denied.blocking_robot == drive.robot);

    // Маршрутный поток продвинулся раньше свежего State. Резерв остаётся.
    bases[0].reached = 1;
    drive.pose = ObservedTrafficPose{0, 0, "drive-s0", 0};
    CHECK_FALSE(gate.check(scene.graph, scene.robots, bases, entry).granted);

    drive.node = "R";
    drive.pose = ObservedTrafficPose{10, 0, "another-s0", 2};
    CHECK_FALSE(gate.check(scene.graph, scene.robots, bases, entry).granted);
    drive.pose = ObservedTrafficPose{10, 0, "drive-s0-a2-s0", 2};
    CHECK_FALSE(gate.check(scene.graph, scene.robots, bases, entry).granted);

    drive.pose = ObservedTrafficPose{10, 0, "drive-s0-a2", 2};
    CHECK(gate.check(scene.graph, scene.robots, bases, entry).granted);
}

TEST_CASE("Assignment and base use the same free detour", "[point-passage]") {
    Layout scene;
    const auto base = scene.origin(0, Layout::Left);
    auto wanted = base;
    wanted.nodes.push_back(Layout::Right);
    wanted.edges.push_back(Layout::Across);
    routing::Router router(scene.graph, 1);
    const std::vector<std::uint32_t> bypass{Layout::AroundIn, Layout::AroundOut};

    const AssignmentTraffic assignment(scene.graph, scene.robots, {{base.robot, base}});
    const std::array<std::uint32_t, 1> goal{Layout::Right};
    const auto route = assignment.assess(router, base.robot, Layout::Left, goal, true);
    REQUIRE(route);
    CHECK(route->route.edges == bypass);

    const auto choice = FixedRouteGate{}.plan_extension(scene.graph, scene.robots, std::span(&base, 1), wanted,
        [](auto) { return true; }, &router);
    REQUIRE(choice.granted);
    REQUIRE(choice.detour);
    CHECK(choice.detour->edges == bypass);
}

TEST_CASE("A proposed stop can close the departure before the waiter moves", "[point-passage]") {
    Layout scene;
    scene.robots[1].node = "W";
    const PointPassage current(scene.graph, scene.robots, {});
    REQUIRE(current.clear("drive", Layout::Across, Layout::Right));
    const PointPassage after(scene.graph, scene.robots, {}, ProjectedStop{"park", Layout::Stop});
    CHECK_FALSE(after.clear("drive", Layout::Across, Layout::Right));
}

TEST_CASE("A live robot with unknown dimensions cannot be treated as a point", "[point-passage]") {
    Layout scene;
    scene.robots[1].radius.reset();
    const auto base = scene.origin(0, Layout::Left);
    auto wanted = base;
    wanted.nodes.push_back(Layout::Right);
    wanted.edges.push_back(Layout::Across);
    const auto result = FixedRouteGate{}.check(scene.graph, scene.robots, std::span(&base, 1), wanted);
    CHECK_FALSE(result.granted);
    CHECK(result.reason == "robot park has unknown traffic dimensions");
}
