#include "../support/NetworkFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>

namespace traffic_planning_core::test {

TEST_CASE("One-way arcs never create an implicit reverse edge", "[network]") {
    auto input = two_way_road();
    input.edges = {{"am", "A", "M"}, {"mb", "M", "B"}};
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK(graph.nodes.at("A").incoming.empty());
    CHECK(graph.nodes.at("B").outgoing.empty());
    REQUIRE(graph.transitions.size() == 1);
    CHECK(graph.transitions.front().from == "A");
    CHECK(graph.transitions.front().to == "B");
    CHECK(graph.transitions.front().length_m == 3);
}

TEST_CASE("Four directed arcs use two lanes and one section", "[network][passage]") {
    auto input = two_way_road();
    input.edges[0].max_speed = 0.5;
    input.edges[0].cost = 12;
    input.edges[1].max_speed = 1.0;
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    REQUIRE(graph.lanes.size() == 2);
    const auto& am = graph.edges.at("am");
    const auto& ma = graph.edges.at("ma");
    CHECK(am.lane == ma.lane);
    CHECK(am.along_lane != ma.along_lane);
    CHECK(am.edge.max_speed == 0.5);
    CHECK(ma.edge.max_speed == 1.0);
    CHECK(am.edge.cost == 12);
    CHECK(am.length_m == 1);
    REQUIRE(graph.sections.size() == 1);
    CHECK(graph.sections.front().lanes.size() == 2);
    CHECK(graph.sections.front().mode == TrafficMode::Automatic);
    REQUIRE(graph.transitions.size() == 2);
    CHECK(graph.transitions[0].edges == std::vector<std::string>{"am", "mb"});
    CHECK(graph.transitions[1].edges == std::vector<std::string>{"bm", "ma"});
}

TEST_CASE("Different sampling of the same line preserves its passage and original shape", "[network][passage]") {
    auto input = two_way_road();
    input.edges[1].shape = {{0.75, 0}, {0.5, 0}};
    input.edges[1].passage_id = "lane-A";
    std::ranges::reverse(input.edges);
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK(graph.edges.at("am").lane == graph.edges.at("ma").lane);
    CHECK(graph.edges.at("ma").edge.shape.size() == 2);
}

TEST_CASE("Shared endpoints do not merge parallel trajectories", "[network][passage]") {
    NetworkDefinition input{
        .nodes = {{"A", {0, 0}}, {"B", {4, 0}}},
        .edges = {{"ab", "A", "B", {{2, 1}}}, {"ba", "B", "A", {{2, 1}}},
                  {"other", "B", "A", {{2, -1}}}}
    };
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    REQUIRE(graph.lanes.size() == 2);
    CHECK(graph.edges.at("ab").lane == graph.edges.at("ba").lane);
    CHECK(graph.edges.at("ab").lane != graph.edges.at("other").lane);
    CHECK(graph.edges.at("ab").length_m == 2 * std::hypot(2.0, 1.0));
    CHECK(graph.sections.size() == 2);
}

TEST_CASE("Explicit passage conflicts and ambiguous automatic links are diagnosed", "[network][passage]") {
    NetworkDefinition input{
        .nodes = {{"A", {0, 0}}, {"B", {4, 0}}},
        .edges = {{"ab", "A", "B"}, {"ba", "B", "A"}}
    };
    input.edges[0].passage_id = "main";
    SECTION("same identifier but different geometry") {
        input.edges[1].passage_id = "main";
        input.edges[1].shape = {{2, 1}};
        const auto result = prepare(input);
        REQUIRE_FALSE(result.has_value());
        CHECK(reports(result.error(), NetworkError::IncompatiblePassage, "ba"));
    }
    SECTION("two explicit roads and an ambiguous third edge") {
        input.edges[1].passage_id = "separate";
        input.edges.push_back({"unknown", "A", "B"});
        const auto result = prepare(input);
        REQUIRE_FALSE(result.has_value());
        CHECK(reports(result.error(), NetworkError::IncompatiblePassage, "unknown"));
    }
}

TEST_CASE("Explicit sections retain direction and cannot claim a lane twice", "[network][section]") {
    auto input = two_way_road();
    input.sections = {{"main", {"bm", "ma"}, TrafficMode::SameDirection}};
    const auto env = prepare(input).value();
    const auto& sections = env.network().sections;
    REQUIRE(sections.size() == 1);
    REQUIRE(sections.front().lanes.size() == 2);
    CHECK(sections.front().mode == TrafficMode::SameDirection);
    CHECK(sections.front().lanes.front().forward == env.network().edges.at("bm").along_lane);
    SECTION("overlap via reverse direction") {
        input.sections.push_back({"other", {"am"}, TrafficMode::Exclusive});
    }
    SECTION("broken order") { input.sections.front().edges = {"bm", "am"}; }
    SECTION("missing edge") { input.sections.front().edges = {"absent"}; }
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().front().error == NetworkError::InvalidSection);
}

TEST_CASE("Closed arcs stay on the physical map but split usable connectivity", "[network]") {
    auto input = two_way_road();
    input.nodes[1].rules = {};
    input.edges[2].max_speed = 0;
    input.edges[3].max_speed = 0;
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK(graph.edges.size() == 4);
    CHECK(graph.lanes.size() == 2);
    CHECK(graph.component_count == 2);
    CHECK(graph.nodes.at("B").neighbours.contains("M"));
    CHECK(graph.nodes.at("B").outgoing.empty());
    CHECK(graph.nodes.at("M").component != graph.nodes.at("B").component);
    CHECK(graph.nodes.at("A").component == graph.nodes.at("M").component);
}

TEST_CASE("Invalid topology returns identified issues without a partial environment", "[network][validation]") {
    auto input = two_way_road();
    input.nodes.push_back(input.nodes.front());
    input.edges.push_back({"am", "A", "B"});
    input.edges.push_back({"lost", "A", "absent"});
    input.edges.push_back({"loop", "A", "A"});
    input.edges.push_back({"zero", "A", "B", {{0, 0}}});
    input.edges.push_back({"negative", "A", "B", {}, -1.0});
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::DuplicateId, "A"));
    CHECK(reports(result.error(), NetworkError::DuplicateId, "am"));
    CHECK(reports(result.error(), NetworkError::UnknownEndpoint, "lost"));
    CHECK(reports(result.error(), NetworkError::SelfLoop, "loop"));
    CHECK(reports(result.error(), NetworkError::InvalidShape, "zero"));
    CHECK(reports(result.error(), NetworkError::InvalidEdge, "negative"));
}

TEST_CASE("An explicit map must be identifiable, nonempty and finite", "[network][validation]") {
    CHECK_FALSE(TrafficPlanner{}.prepare_environment({}, two_way_road()).has_value());
    CHECK_FALSE(prepare({}).has_value());
    auto input = two_way_road();
    input.nodes[0].heading = std::numeric_limits<double>::quiet_NaN();
    input.nodes[2].position_tolerance = PositionTolerance{-1, 1, 0};
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::InvalidNode, "A"));
    CHECK(reports(result.error(), NetworkError::InvalidNode, "B"));
}

TEST_CASE("Unknown rules never become implicit permissions", "[network][validation]") {
    auto input = two_way_road();
    input.nodes[0].rules.usage = static_cast<NodeUsage>(99);
    input.nodes[2].rules.destination = static_cast<Permission>(99);
    input.stations = {{"s", static_cast<StationKind>(99), {0, 1}, {"A"}}};
    input.edges[0].heading_reference = static_cast<HeadingReference>(99);
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::InvalidNode, "A"));
    CHECK(reports(result.error(), NetworkError::InvalidNode, "B"));
    CHECK(reports(result.error(), NetworkError::InvalidStation, "s"));
    CHECK(reports(result.error(), NetworkError::InvalidEdge, "am"));
}

TEST_CASE("A transition cannot overflow even if each segment has a finite length", "[network][validation]") {
    auto input = two_way_road();
    input.nodes[0].position.x = -1e308;
    input.nodes[2].position.x = 1e308;
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::InvalidShape, "mb"));
}

TEST_CASE("Speed and blocked zones retain their physical polygons", "[network][zones]") {
    auto input = two_way_road();
    input.zones = {{"slow", ZoneKind::SpeedLimit, {{0, 0}, {1, 0}, {0, 1}}, 0.4},
                   {"closed", ZoneKind::Blocked, {{0, 0}, {2, 0}, {2, 2}, {0, 2}}}};
    const auto env = prepare(input).value();
    CHECK(env.network().zones.at("slow").max_speed == 0.4);
    CHECK(env.network().zones.at("closed").vertices.size() == 4);
    SECTION("self intersection") { input.zones[0].vertices = {{0, 0}, {2, 2}, {2, 0}, {0, 2}}; }
    SECTION("zero speed") { input.zones[0].max_speed = 0; }
    SECTION("no area") { input.zones[0].vertices = {{0, 0}, {1, 1}, {2, 2}}; }
    SECTION("non-finite vertex") { input.zones[0].vertices[0].x = std::numeric_limits<double>::infinity(); }
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::InvalidZone, "slow"));
}

TEST_CASE("Changing a map version creates a separate network and rejects the old snapshot", "[network]") {
    const TrafficPlanner planner;
    const auto old = prepare(two_way_road()).value();
    auto update = two_way_road();
    update.nodes[1].rules.usage = NodeUsage::Waypoint;
    const auto revised = planner.prepare_environment({"warehouse", 11, 1}, update).value();
    CHECK(old.network().transitions.size() == 2);
    CHECK(revised.network().transitions.size() == 4);
    const PlanningSnapshot snapshot{{old.id, 125}, {}, {}};
    const PlanningState state;
    CHECK(planner.plan({revised, snapshot, state}) == std::unexpected(PlanningError::EnvironmentMismatch));
}

} // namespace traffic_planning_core::test
