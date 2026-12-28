#include "../support/NetworkFixture.hpp"

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>

namespace traffic_planning_core::test {
namespace {

NetworkDefinition quarter_turn(int count) {
    NetworkDefinition input;
    input.nodes.push_back({"C", {3, 0}});
    for (int i = 1; i <= count; ++i) {
        const double angle = std::numbers::pi * i / (2 * (count + 1));
        input.nodes.push_back(transit("T" + std::to_string(i), {3 * std::cos(angle), 3 * std::sin(angle)}));
    }
    input.nodes.push_back({"D", {0, 3}});
    for (std::size_t i = 1; i < input.nodes.size(); ++i) {
        const auto& from = input.nodes[i - 1].id;
        const auto& to = input.nodes[i].id;
        input.edges.push_back({from + "-" + to, from, to});
        input.edges.push_back({to + "-" + from, to, from});
    }
    return input;
}

} // namespace

TEST_CASE("Ordinary and operator waypoints with two neighbours retain their own decisions", "[maps]") {
    auto input = two_way_road();
    SECTION("legacy point") { input.nodes[1].rules = {}; }
    SECTION("operator waypoint") { input.nodes[1].rules.usage = NodeUsage::Waypoint; }
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK(graph.nodes.at("M").point.rules.usage == input.nodes[1].rules.usage);
    CHECK(graph.transitions.size() == 4);
    CHECK(graph.destinations("M") == std::vector<std::string>{"M"});
}

TEST_CASE("A quarter turn with 7, 20 or 49 transit points has one transition in each direction",
          "[maps][transit]") {
    for (int count : {7, 20, 49}) {
        CAPTURE(count);
        const auto input = quarter_turn(count);
        const auto env = prepare(input).value();
        const auto& graph = env.network();
        const auto segments = input.nodes.size() - 1;
        CHECK(graph.nodes.size() == input.nodes.size());
        CHECK(graph.edges.size() == 2 * segments);
        CHECK(graph.lanes.size() == segments);
        REQUIRE(graph.sections.size() == 1);
        CHECK(graph.sections.front().lanes.size() == segments);
        REQUIRE(graph.transitions.size() == 2);
        const auto& forward = graph.transitions.front();
        const auto& reverse = graph.transitions.back();
        REQUIRE(forward.edges.size() == segments);
        REQUIRE(reverse.edges.size() == segments);
        CHECK(forward.from == "C");
        CHECK(forward.to == "D");
        CHECK(reverse.from == "D");
        CHECK(reverse.to == "C");
        CHECK(std::abs(forward.length_m - 1.5 * std::numbers::pi) < 0.01);
        for (std::size_t i = 0; i < segments; ++i) {
            CHECK(forward.edges[i] == input.edges[2 * i].id);
            CHECK(reverse.edges[segments - i - 1] == input.edges[2 * i + 1].id);
        }
        for (int i = 1; i <= count; ++i) {
            const auto& node = graph.nodes.at("T" + std::to_string(i));
            CHECK_FALSE(node.allows_stop());
            CHECK_FALSE(node.allows_destination());
            CHECK_FALSE(node.allows_rotation());
        }
    }
}

TEST_CASE("Stations distinguish waiting, parking, shared approaches and direct addressing", "[maps][station]") {
    NetworkDefinition input{
        .nodes = {{"W1", {0, 0}}, {"P1", {1, 0}}, {"P2", {2, 0}}},
        .edges = {{"a", "W1", "P1"}, {"b", "P1", "P2"}, {"c", "P2", "direct"}},
        .stations = {{"w", StationKind::Waiting, {0, 1}, {"W1"}},
                     {"p", StationKind::Parking, {1, 1}, {"P1", "P2"}},
                     {"second", StationKind::Loading, {2, 1}, {"P2"}},
                     {"direct", StationKind::Charging, {3, 0}}}
    };
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK(graph.nodes.size() == 4);
    CHECK(graph.stations.at("w").kind == StationKind::Waiting);
    CHECK(graph.stations.at("p").kind == StationKind::Parking);
    CHECK(graph.destinations("p") == std::vector<std::string>{"P1", "P2"});
    CHECK(graph.destinations("second") == std::vector<std::string>{"P2"});
    CHECK(graph.destinations("direct") == std::vector<std::string>{"direct"});
    CHECK(graph.destinations("missing").empty());
    input.nodes[1].rules.destination = Permission::Forbidden;
    const auto restricted = prepare(input).value();
    CHECK(restricted.network().destinations("p") == std::vector<std::string>{"P2"});
}

TEST_CASE("Through traffic and endpoint permissions are independent", "[maps][rules]") {
    auto input = two_way_road();
    input.nodes[1].rules = {.through = false};
    input.nodes[2].rules.stop = Permission::Forbidden;
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK_FALSE(graph.nodes.at("M").point.rules.through);
    CHECK(graph.nodes.at("M").allows_destination());
    CHECK(graph.nodes.at("B").point.rules.through);
    CHECK_FALSE(graph.nodes.at("B").allows_rotation());
    CHECK(graph.destinations("B").empty());
}

TEST_CASE("A single invalid map reports multiple traffic rule violations", "[maps][validation]") {
    auto input = two_way_road();
    input.nodes[1].rules.stop = Permission::Allowed;
    input.nodes[1].actions = {"pickup"};
    input.nodes.push_back({"W", {1, 1}, {NodeUsage::Waypoint, Permission::Forbidden, Permission::Allowed}});
    input.edges.push_back({"branch", "M", "W"});
    input.stations.push_back({"s", StationKind::Parking, {0, 1}, {"M", "missing"}});
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::ConflictingRules, "M"));
    CHECK(reports(result.error(), NetworkError::TransitAction, "M"));
    CHECK(reports(result.error(), NetworkError::TransitBranch, "M"));
    CHECK(reports(result.error(), NetworkError::ConflictingRules, "W"));
    CHECK(reports(result.error(), NetworkError::ForbiddenApproach, "s"));
    CHECK(reports(result.error(), NetworkError::UnknownApproach, "s"));
}

TEST_CASE("Transit cannot turn back when the only forward exit closes", "[maps][transit]") {
    auto input = two_way_road();
    input.edges[2].max_speed = 0;
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::TransitDeadEnd, "M"));
}

TEST_CASE("A ring made solely of transit points has no decision boundary", "[maps][transit]") {
    NetworkDefinition input{
        .nodes = {transit("A", {0, 0}), transit("B", {1, 0}), transit("C", {1, 1})},
        .edges = {{"ab", "A", "B"}, {"bc", "B", "C"}, {"ca", "C", "A"}}
    };
    const auto result = prepare(input);
    REQUIRE_FALSE(result.has_value());
    CHECK(reports(result.error(), NetworkError::TransitCycle, "A"));
    input.nodes[0].rules.usage = NodeUsage::Waypoint;
    const auto env = prepare(input).value();
    REQUIRE(env.network().transitions.size() == 1);
    CHECK(env.network().transitions.front().edges.size() == 3);
    CHECK(env.network().sections.size() == 1);
}

TEST_CASE("Crossing paths without a shared node remain disconnected", "[maps][crossing]") {
    NetworkDefinition input{
        .nodes = {{"W", {-1, 0}}, {"E", {1, 0}}, {"S", {0, -1}}, {"N", {0, 1}}},
        .edges = {{"we", "W", "E"}, {"sn", "S", "N"}}
    };
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK(graph.component_count == 2);
    CHECK(graph.nodes.size() == 4);
    CHECK(graph.transitions.size() == 2);
    CHECK(graph.nodes.at("W").component != graph.nodes.at("S").component);
}

TEST_CASE("The spur n067 has one physical exit through n053 and does not become parking", "[maps][spur]") {
    NetworkDefinition input{
        .nodes = {{"n021", {0, 0}}, {"n053", {1, 0}}, {"n067", {1, 1}}, {"n054", {2, 0}}},
        .edges = {{"in", "n053", "n067"}, {"out", "n067", "n053"},
                  {"left", "n021", "n053"}, {"right", "n053", "n054"}}
    };
    const auto env = prepare(input).value();
    const auto& graph = env.network();
    CHECK(graph.nodes.at("n067").neighbours == std::set<std::string>{"n053"});
    CHECK(graph.nodes.at("n067").outgoing == std::vector<std::string>{"out"});
    CHECK(graph.nodes.at("n053").neighbours.size() == 3);
    CHECK(graph.sections.size() == 3);
    CHECK(graph.stations.empty());
}

} // namespace traffic_planning_core::test
