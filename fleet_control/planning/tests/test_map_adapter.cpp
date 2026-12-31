#include "planning/PlanningCoordinator.hpp"
#include "planning/environment/MapAdapter.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <string>
#include <variant>
#include <vector>

namespace {

namespace adapter = fleet_control::planning::environment;
namespace traffic = traffic_planning_core;
using nlohmann::json;

const traffic::EnvironmentId version{"floor", 5, 2};

json road_map() {
    return json::parse(R"({
        "width": 60, "height": 40, "meta": {"resolution": 0.5, "origin": [10, -4]},
        "waypoints": [{"id":"A", "u":4, "v":34, "theta":0.2}, {"id":"B", "u":24, "v":34}],
        "edges": [{"id":"ab", "from":"A", "to":"B", "maxSpeed":1.5, "cost":2}]
    })");
}

json speed_zone(const std::string& id, double speed) {
    return {{"id", id}, {"type", "SPEED_LIMIT"}, {"maximumSpeed", speed},
            {"vertices", {{{"u",12},{"v",32}}, {{"u",16},{"v",32}},
                          {{"u",16},{"v",36}}, {{"u",12},{"v",36}}}}};
}

json bent_road() {
    return json::parse(R"({
        "degree":1, "knotVector":[0,0,0.5,1,1],
        "controlPoints":[{"x":12,"y":-1},{"x":17,"y":4},{"x":22,"y":-1}]
    })");
}

TEST_CASE("A database body uses the record identity and converts image coordinates to metres") {
    const auto result = adapter::prepare_map(version, road_map());
    REQUIRE(result.has_value());
    CHECK(result->id == version);
    const auto& graph = result->network();
    CHECK(graph.nodes.at("A").point.position == traffic::Point{12, -1});
    CHECK(graph.nodes.at("B").point.position == traffic::Point{22, -1});
    CHECK(graph.edges.at("ab").length_m == 10.);
    CHECK(graph.edges.at("ab").edge.cost == 2.);
    CHECK(graph.edges.at("ab").edge.max_speed == 1.5);
    CHECK(graph.nodes.at("B").outgoing.empty());
}

TEST_CASE("The map origin rotates waypoints, stations and zone vertices together, preserving world headings") {
    auto map = road_map();
    map["meta"]["origin"].push_back(std::numbers::pi / 2.);
    map["zones"] = json::array({speed_zone("slow", 0.4)});
    map["stations"] = json::parse(R"([{"id":"P","kind":"parking","u":6,"v":30,"interactionNodeIds":["A"]}])");
    const auto result = adapter::prepare_map(version, map);
    REQUIRE(result.has_value());
    const auto& graph = result->network();
    const auto& a = graph.nodes.at("A").point;
    CHECK(std::abs(a.position.x - 7.) < 1e-12);
    CHECK(std::abs(a.position.y + 2.) < 1e-12);
    CHECK(a.heading == 0.2);
    const auto& parking = graph.stations.at("P");
    CHECK(parking.kind == traffic::StationKind::Parking);
    CHECK(std::abs(parking.position.x - 5.) < 1e-12);
    CHECK(std::abs(parking.position.y + 1.) < 1e-12);
    CHECK(graph.edges.at("ab").zone_speed_limit == 0.4);
}

TEST_CASE("Opposite directions share a passage while retaining their individual restrictions") {
    auto map = road_map();
    map["edges"].push_back({{"id","ba"}, {"from","B"}, {"to","A"}, {"maxSpeed",0}, {"cost",-2}});
    auto& edge = map["edges"][0];
    edge["orientation"] = 0.4;
    edge["reachOrientationBeforeEntering"] = true;
    edge["maximumRotationSpeed"] = 0.7;
    edge["maximumMobileRobotHeight"] = 2.2;
    edge["minimumLoadHandlingDeviceHeight"] = 0.12;
    edge["corridor"] = {{"leftWidth",0.3}, {"rightWidth",0.5}, {"corridorReferencePoint","CONTOUR"}};
    edge["actions"] = json::parse(R"([{"actionId":"a1","actionType":"signal","blockingType":"NONE"}])");

    const auto result = adapter::prepare_map(version, map);
    REQUIRE(result.has_value());
    const auto& graph = result->network();
    REQUIRE(graph.lanes.size() == 1);
    const auto& forward = graph.edges.at("ab");
    const auto& reverse = graph.edges.at("ba");
    CHECK(forward.along_lane != reverse.along_lane);
    CHECK(reverse.edge.max_speed == 0.);
    CHECK(reverse.edge.cost == 0.);
    CHECK(graph.nodes.at("B").outgoing.empty());
    CHECK(forward.edge.heading_reference == traffic::HeadingReference::Tangential);
    CHECK(forward.edge.heading == 0.4);
    CHECK(forward.edge.align_before_entry);
    CHECK(forward.edge.max_rotation_speed == 0.7);
    CHECK(forward.edge.max_height == 2.2);
    CHECK(forward.edge.min_device_height == 0.12);
    REQUIRE(forward.edge.corridor.has_value());
    CHECK(forward.edge.corridor->reference == traffic::CorridorReference::Contour);
    CHECK(forward.edge.corridor->left == 0.3);
    CHECK(forward.edge.corridor->right == 0.5);
    CHECK(forward.edge.actions == std::vector<std::string>{"signal"});
}

TEST_CASE("The strictest zone applies even if both endpoints are outside it") {
    auto map = road_map();
    map["zones"] = json::array({speed_zone("first", 1.), speed_zone("second", 0.35)});
    double expected = 0.35;
    SECTION("overlapping speed limits") {}
    SECTION("blocked area overrides speed limits") {
        auto blocked = speed_zone("closed", 0.);
        blocked["type"] = "BLOCKED";
        blocked.erase("maximumSpeed");
        map["zones"].push_back(blocked);
        expected = 0.;
    }
    const auto result = adapter::prepare_map(version, map);
    REQUIRE(result.has_value());
    CHECK(result->network().edges.at("ab").zone_speed_limit == expected);
}

TEST_CASE("A polyline in world metres has its own physical lane and crosses a different zone") {
    auto map = road_map();
    map["edges"][0]["trajectory"] = bent_road();
    map["edges"].push_back({{"id","ba"}, {"from","B"}, {"to","A"}});
    auto slow = speed_zone("corner", 0.6);
    for (auto& vertex : slow["vertices"]) vertex["v"] = vertex.at("v").get<int>() - 10;
    map["zones"] = json::array({slow});
    const auto result = adapter::prepare_map(version, map);
    REQUIRE(result.has_value());
    const auto& graph = result->network();
    CHECK(graph.lanes.size() == 2);
    const auto& bend = graph.edges.at("ab");
    CHECK(bend.edge.shape == std::vector<traffic::Point>{{17., 4.}});
    CHECK(std::abs(bend.length_m - 2 * std::hypot(5., 5.)) < 1e-12);
    CHECK(bend.zone_speed_limit == 0.6);
    CHECK(graph.edges.at("ba").edge.max_speed == 1.);
    CHECK_FALSE(graph.edges.at("ba").zone_speed_limit.has_value());
}

TEST_CASE("A named passage cannot combine incompatible paths") {
    auto map = road_map();
    map["edges"][0]["trajectory"] = bent_road();
    map["edges"][0]["passageId"] = "shared";
    map["edges"].push_back({{"id","ba"}, {"from","B"}, {"to","A"}, {"passageId","shared"}});
    const auto result = adapter::prepare_map(version, map);
    REQUIRE_FALSE(result.has_value());
    const auto& issue = result.error().at(0);
    CHECK(std::get<traffic::NetworkError>(issue.code) == traffic::NetworkError::IncompatiblePassage);
    CHECK(issue.related == "shared");
}

TEST_CASE("Malformed input does not produce a partial environment") {
    auto map = road_map();
    SECTION("invalid JSON") { map = json::parse("{", nullptr, false); }
    SECTION("invalid resolution") { map["meta"]["resolution"] = 0; }
    SECTION("invalid origin") { map["meta"]["origin"] = {1}; }
    SECTION("invalid position") { map["waypoints"][0]["u"] = std::numeric_limits<double>::infinity(); }
    SECTION("incomplete document") { map.erase("edges"); }
    SECTION("invalid road list") { map["edges"] = json::object(); }
    SECTION("invalid endpoint") { map["edges"][0]["to"] = "missing"; }
    SECTION("invalid rule type") { map["waypoints"][0]["compassNode"] = nullptr; }
    SECTION("invalid transit override") {
        map["waypoints"][0]["compassNode"] = {{"version",1}, {"usage","transit"}, {"plannedStop","automatic"}};
    }
    SECTION("invalid station version") {
        map["stations"] = json::parse(R"([{"id":"P","kind":"parking","u":4,"v":5,
                                           "interactionNodeIds":["A"],"compassStation":{"version":9}}])");
    }
    SECTION("invalid limit") { map["zones"] = json::array({speed_zone("bad", 0.)}); }
    SECTION("disconnected polyline") {
        map["edges"][0]["trajectory"] = bent_road();
        map["edges"][0]["trajectory"]["controlPoints"][0]["x"] = 11;
    }
    SECTION("discontinuous knot vector") {
        map["edges"][0]["trajectory"] = bent_road();
        map["edges"][0]["trajectory"]["knotVector"][2] = 0.;
    }
    const auto result = adapter::prepare_map(version, map);
    REQUIRE_FALSE(result.has_value());
    CHECK_FALSE(result.error().empty());
}

TEST_CASE("Unsupported restrictions cannot silently turn into open roads") {
    auto map = road_map();
    SECTION("nonlinear trajectory") {
        map["edges"][0]["trajectory"] = bent_road();
        map["edges"][0]["trajectory"]["degree"] = 2;
    }
    SECTION("corridor release") {
        map["edges"][0]["corridor"] = {{"leftWidth",1}, {"rightWidth",1}, {"releaseRequired",true}};
    }
    SECTION("unrecognised zone") { map["zones"] = json::parse(R"([{"id":"Z","type":"DIRECTED"}])"); }
    SECTION("manual section format") { map["trafficSections"] = json::parse(R"([{"id":"S"}])"); }
    const auto result = adapter::prepare_map(version, map);
    REQUIRE_FALSE(result.has_value());
    const auto& issue = result.error().at(0);
    CHECK(std::get<adapter::MapError>(issue.code) == adapter::MapError::UnsupportedFeature);
    CHECK_FALSE(issue.object_id.empty());
    CHECK_FALSE(issue.field.empty());
}

TEST_CASE("Record identity wins over conflicting copies in a document") {
    auto map = road_map();
    SECTION("wrong map") { map["id"] = "other"; }
    SECTION("wrong saved version") { map["version"] = 6; }
    const auto result = adapter::prepare_map(version, map);
    REQUIRE_FALSE(result.has_value());
    CHECK(std::get<adapter::MapError>(result.error().at(0).code) == adapter::MapError::RecordMismatch);
}

TEST_CASE("A new map version preserves the old network and rejects observations from it") {
    auto map = road_map();
    const auto previous = adapter::prepare_map(version, map);
    REQUIRE(previous.has_value());

    auto updated = version;
    ++updated.map_version;
    map["edges"][0]["maxSpeed"] = 0.;
    const auto current = adapter::prepare_map(updated, map);
    REQUIRE(current.has_value());
    CHECK(previous->network().nodes.at("A").outgoing.size() == 1);
    CHECK(current->network().nodes.at("A").outgoing.empty());

    const traffic::PlanningSnapshot stale{{previous->id, 1}, {}, {}};
    const auto result = fleet_control::planning::PlanningCoordinator{}.assess_traffic(*current, stale, {}, {256});
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error() == traffic::PlanningError::EnvironmentMismatch);
}

} // namespace
