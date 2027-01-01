#include "maps/MissionStops.hpp"
#include "planning/environment/MapAdapter.hpp"

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>
#include <vector>

namespace {
namespace env = fleet_control::planning::environment;

nlohmann::json approaches() {
    return nlohmann::json::parse(R"({
        "width": 24, "height": 16, "meta": {"resolution": 1, "origin": [0,0]},
        "waypoints": [{"id":"A","u":2,"v":6},{"id":"X","u":6,"v":6},
                      {"id":"Y","u":10,"v":6},{"id":"B","u":14,"v":6}],
        "stations": [{"id":"S","kind":"loading","u":8,"v":4,"interactionNodeIds":["X","Y"]}],
        "edges": [{"id":"ax","from":"A","to":"X"},{"id":"yb","from":"Y","to":"B"}]
    })");
}

TEST_CASE("Two reachable pairs do not imply a continuous mission through a station") {
    const auto map = env::prepare_map({"floor", 1, 1}, approaches()).value();
    const auto& network = map.network();
    CHECK_FALSE(check_stops(network, std::vector<std::string>{"A", "S"}));
    CHECK_FALSE(check_stops(network, std::vector<std::string>{"S", "B"}));
    const auto viable = mission_arrivals(network, std::vector<std::string>{"S", "B"}).value();
    CHECK(viable.front() == std::vector<std::string>{"Y"});
    const auto issue = check_stops(network, std::vector<std::string>{"A", "S", "B"});
    REQUIRE(issue);
    CHECK(issue->reason == StopIssue::Reason::Disconnected);
    CHECK(issue->step == 2);
}

TEST_CASE("An open directed link between approaches permits a continuous mission") {
    auto body = approaches();
    body["edges"].push_back({{"id","xy"}, {"from","X"}, {"to","Y"}});
    const auto map = env::prepare_map({"floor", 1, 1}, body).value();
    const auto& network = map.network();
    CHECK_FALSE(check_stops(network, std::vector<std::string>{"A", "S", "B"}));
    CHECK_FALSE(check_stops(network, std::vector<std::string>{"A", "A", "X"}));
    CHECK(check_stops(network, std::vector<std::string>{"B", "A"}));
}

TEST_CASE("A closed road or a forbidden destination blocks admission") {
    const auto map = env::prepare_map({"floor", 1, 1}, approaches()).value();
    auto network = map.network();
    SECTION("closed by zone") {
        network.edges.at("ax").zone_speed_limit = 0.;
        auto issue = check_stops(network, std::vector<std::string>{"A", "S"});
        REQUIRE(issue);
        CHECK(issue->reason == StopIssue::Reason::Disconnected);
    }
    SECTION("junction") {
        network.nodes.at("A").junction = true;
        auto issue = check_stops(network, std::vector<std::string>{"A"});
        REQUIRE(issue);
        CHECK(issue->reason == StopIssue::Reason::InvalidStop);
    }
    SECTION("unknown target") {
        auto issue = check_stops(network, std::vector<std::string>{"A", "removed"});
        REQUIRE(issue);
        CHECK(issue->reason == StopIssue::Reason::UnknownNode);
        CHECK(issue->step == 1);
    }
}

} // namespace
