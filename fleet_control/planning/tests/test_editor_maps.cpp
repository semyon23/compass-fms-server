#include "planning/environment/MapAdapter.hpp"
#include "traffic_planning_core/TrafficPlanner.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <ranges>
#include <string>
#include <variant>
#include <vector>

namespace {

namespace adapter = fleet_control::planning::environment;
namespace traffic = traffic_planning_core;
using nlohmann::json;

json editor_map(const std::string& name) {
    std::ifstream file(std::filesystem::path{EDITOR_MAPS_DIR} / (name + ".compass.json"));
    REQUIRE(file.is_open());
    const auto document = json::parse(file);
    REQUIRE(document.at("format") == "compass-fms-map");
    REQUIRE(document.at("formatVersion") == 1);
    return document.at("map");
}

auto prepare(const json& map) {
    return adapter::prepare_map({map.at("id").get<std::string>(), map.at("version").get<std::uint64_t>(), 3}, map);
}

auto route(const traffic::PlanningEnvironment& environment, const std::string& from, const std::string& to) {
    const traffic::PlanningSnapshot snapshot{{environment.id, 1}, {}, {}, {{"R1", from, 1.}}};
    const traffic::PlanningState state;
    return traffic::TrafficPlanner{}.evaluate_route({environment, snapshot, state}, {"probe", "R1", to});
}

TEST_CASE("Editor 01 keeps legacy points automatic without migrating the document") {
    const auto map = editor_map("01-legacy");
    const auto original = map;
    const auto result = prepare(map);
    REQUIRE(result.has_value());
    CHECK(result->id == traffic::EnvironmentId{"lab-01-legacy", 1, 3});
    CHECK(result->network().nodes.at("M").point.rules.usage == traffic::NodeUsage::Automatic);
    CHECK(result->network().lanes.size() == 2);
    CHECK(map == original);
}

TEST_CASE("Editor 02 to 04 keep the full shape of both directions through a sampled turn") {
    const auto check_turn = [](const std::string& name, std::size_t count) {
        CAPTURE(name);
        const auto result = prepare(editor_map(name));
        REQUIRE(result.has_value());
        const auto& graph = result->network();
        CHECK(graph.lanes.size() == count + 1);
        REQUIRE(graph.transitions.size() == 2);
        for (const auto& [id, point] : graph.nodes) {
            if (id == "C" || id == "D") continue;
            CHECK(point.point.rules.usage == traffic::NodeUsage::Transit);
            CHECK_FALSE(point.allows_stop());
            CHECK_FALSE(point.allows_rotation());
            CHECK_FALSE(point.allows_destination());
        }
        const auto forward = route(*result, "C", "D").value();
        const auto reverse = route(*result, "D", "C").value();
        CHECK(forward.edges.size() == count + 1);
        CHECK(reverse.edges.size() == count + 1);
        CHECK(std::ranges::equal(forward.nodes, std::views::reverse(reverse.nodes)));
        CHECK(graph.destinations("arcMid").empty());
    };
    check_turn("02-turn-07", 7);
    check_turn("03-turn-20", 20);
    check_turn("04-turn-49", 49);
}

TEST_CASE("Editor 05 distinguishes waiting, parking, shared approaches and direct charging") {
    const auto result = prepare(editor_map("05-stations"));
    REQUIRE(result.has_value());
    const auto& graph = result->network();
    CHECK(graph.stations.at("wait").kind == traffic::StationKind::Waiting);
    CHECK(graph.stations.at("park").kind == traffic::StationKind::Parking);
    CHECK(graph.stations.at("direct").kind == traffic::StationKind::Charging);
    CHECK(graph.destinations("wait") == std::vector<std::string>{"W1"});
    CHECK(graph.destinations("park") == std::vector<std::string>{"P1", "P2"});
    CHECK(graph.destinations("load") == std::vector<std::string>{"P2"});
    CHECK(graph.destinations("direct") == std::vector<std::string>{"direct"});
    CHECK_FALSE(graph.nodes.contains("park"));
    const auto& point = graph.nodes.at("W1").point;
    REQUIRE(point.position_tolerance.has_value());
    CHECK(point.position_tolerance->a == 0.08);
    CHECK(point.position_tolerance->b == 0.05);
    CHECK(point.heading_tolerance == 0.1);
}

TEST_CASE("Editor 06 allows arrival and departure at X but excludes through traffic") {
    const auto map = editor_map("06-no-through");
    const auto original = map;
    const auto result = prepare(map);
    REQUIRE(result.has_value());
    CHECK(route(*result, "A", "B").value().nodes == std::vector<std::string>{"A", "U", "B"});
    CHECK(route(*result, "A", "X").value().nodes == std::vector<std::string>{"A", "X"});
    CHECK(route(*result, "X", "B").value().nodes == std::vector<std::string>{"X", "B"});
    CHECK(result->network().destinations("U").empty());
    CHECK(map == original);
}

TEST_CASE("Editor 07 reports conflicting rules, a transit branch, an action and a station approach") {
    const auto result = prepare(editor_map("07-invalid"));
    REQUIRE_FALSE(result.has_value());
    const auto reported = [&](traffic::NetworkError code, const std::string& id) {
        return std::ranges::any_of(result.error(), [&](const adapter::MapIssue& issue) {
            const auto* error = std::get_if<traffic::NetworkError>(&issue.code);
            return error && *error == code && issue.object_id == id;
        });
    };
    CHECK(reported(traffic::NetworkError::ConflictingRules, "T"));
    CHECK(reported(traffic::NetworkError::ConflictingRules, "W"));
    CHECK(reported(traffic::NetworkError::TransitBranch, "T"));
    CHECK(reported(traffic::NetworkError::TransitAction, "T"));
    CHECK(reported(traffic::NetworkError::ForbiddenApproach, "dock"));
}

TEST_CASE("Editor 08 cannot activate a future version of the node rules") {
    const auto map = editor_map("08-unknown");
    const auto original = map;
    const auto result = prepare(map);
    REQUIRE_FALSE(result.has_value());
    REQUIRE(result.error().size() == 1);
    const auto& issue = result.error().front();
    CHECK(std::get<adapter::MapError>(issue.code) == adapter::MapError::UnsupportedVersion);
    CHECK(issue.object_id == "T");
    CHECK(issue.field.ends_with("compassNode.version"));
    CHECK(map == original);
}

TEST_CASE("Editor 09 preserves the single exit from a spur without inventing a parking station") {
    const auto result = prepare(editor_map("09-spur"));
    REQUIRE(result.has_value());
    const auto& graph = result->network();
    CHECK(graph.stations.empty());
    const auto& spur = graph.nodes.at("n067");
    REQUIRE(spur.outgoing.size() == 1);
    CHECK(graph.edges.at(spur.outgoing.front()).edge.to == "n053");
}

} // namespace
