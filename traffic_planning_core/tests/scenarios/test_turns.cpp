#include "../support/AdmissionFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

NetworkDefinition corridor_turn(Permission rule = Permission::Automatic) {
    NetworkDefinition map{.nodes = {{"A", {-3, 0}}, {"B", {0, 0}}, {"C", {4, 0}}, {"G", {-3, 3}}},
                          .edges = {{"ab", "A", "B"}, {"ba", "B", "A"}, {"bc", "B", "C"},
                                    {"cg", "C", "G", {{4, 3}}}, {"ag", "A", "G"}}};
    map.nodes[1].rules.u_turn = rule;
    return map;
}

SippFixture arriving(NetworkDefinition map = corridor_turn()) {
    SippFixture fleet(std::move(map));
    fleet.set_path("R1", "A", {"ab", "bc", "cg"}, 1);
    fleet.at_node(1);
    request_move(fleet, "R1", "G");
    return fleet;
}

TEST_CASE("The end of the issued base determines the first legal exit even before arrival", "[turn]") {
    auto fleet = arriving();
    fleet.on_edge(0, {-1., 0.});
    const auto route = fleet.probe("G").value();
    CHECK(route.edges == std::vector<std::string>{"bc", "cg"});
    const auto plan = choice(fleet);
    CHECK(plan.previous_end == 1);
    CHECK(plan.base_end > 1);
    CHECK(plan.edges == std::vector<std::string>{"ab", "bc", "cg"});
}

TEST_CASE("An invalid old suffix cannot win by the switching margin", "[turn][pbs]") {
    auto fleet = arriving();
    fleet.execution().edges = {"ab", "ba", "ag"};
    const auto group = proposal(fleet, 128, 60s);
    CHECK(group.routes.at("R1").route.edges == std::vector<std::string>{"bc", "cg"});
    CHECK(group.cost.changed_routes == 1);
    CHECK(choice(fleet).base_end > 1);
}

TEST_CASE("Rotation and reversing without rotation both obey the physical passage rule", "[turn]") {
    auto map = corridor_turn();
    map.nodes[1].rules.rotation = Permission::Allowed;
    SECTION("driving backwards") { map.edges[1].heading = 0.; }
    SECTION("turning in place") {}
    auto fleet = arriving(std::move(map));
    fleet.set_path("R1", "B", {"ba", "ag"}, 0);
    fleet.robot().incoming_edge_id = "ab";
    fleet.snapshot.movements.clear();
    const auto& planner = fleet.planner;
    const auto route = planner.evaluate_route({fleet.environment, fleet.snapshot, fleet.state}, {"probe", "R1", "G"});
    REQUIRE(route);
    CHECK(route->edges.front() == "bc");
    CHECK(fleet.probe("G").value().edges.front() == "bc");
    const auto plan = choice(fleet);
    CHECK(plan.reason == FlowReason::Opposing);
    CHECK(plan.required.empty());
}

TEST_CASE("An occupied forward exit cannot justify a forbidden reversal", "[turn]") {
    auto fleet = arriving();
    fleet.add_idle("R2", "C", {4, 0});
    const auto plan = choice(fleet);
    CHECK(plan.base_end == 1);
    CHECK(plan.required.empty());
    CHECK(plan.reason != FlowReason::EndOfRoute);
}

TEST_CASE("The map may authorize a loaded return after a confirmed stop", "[turn]") {
    auto fleet = arriving(corridor_turn(Permission::Allowed));
    fleet.robot().geometry = loaded_robot();
    const auto plan = choice(fleet);
    CHECK(plan.edges == std::vector<std::string>{"ab", "ba", "ag"});
    CHECK(plan.base_end > 1);
}

TEST_CASE("A loaded vehicle still needs permission to rotate during a return", "[turn]") {
    auto map = corridor_turn(Permission::Allowed);
    map.nodes[1].rules.rotation = Permission::Forbidden;
    auto fleet = arriving(std::move(map));
    fleet.robot().geometry = loaded_robot();
    CHECK(fleet.probe("G").value().edges.front() == "bc");
    CHECK(choice(fleet).edges.at(1) == "bc");
}

TEST_CASE("An obstacle on the swept side of the pallet rules out an otherwise legal turn", "[turn]") {
    auto fleet = arriving(corridor_turn(Permission::Allowed));
    fleet.context().occupied.push_back(location(0, -1.).area);
    REQUIRE(fleet.probe("G").value().edges.front() == "ba");
    fleet.robot().geometry = loaded_robot();
    CHECK(fleet.probe("G").value().edges.front() == "bc");
    CHECK(choice(fleet).edges.at(1) == "bc");
}

TEST_CASE("A forbidden return at a dead end and a closed reverse edge are unavailable", "[turn]") {
    auto map = corridor_turn();
    map.edges.erase(map.edges.begin() + 2);
    SECTION("explicit prohibition at a tip") { map.nodes[1].rules.u_turn = Permission::Forbidden; }
    SECTION("one way only") {
        map.nodes[1].rules.u_turn = Permission::Allowed;
        map.edges[1].max_speed = 0.;
    }
    SippFixture fleet(map);
    fleet.set_path("R1", "A", {"ab"}, 1);
    fleet.at_node(1);
    CHECK_FALSE(fleet.probe("G"));
}

TEST_CASE("A U-turn cannot be configured at a transit or no-stop point", "[turn][maps]") {
    auto map = corridor_turn(Permission::Allowed);
    SECTION("transit") { map.nodes[1].rules.usage = NodeUsage::Transit; }
    SECTION("no stop") { map.nodes[1].rules.stop = Permission::Forbidden; }
    const auto env = prepare(map);
    REQUIRE_FALSE(env);
    CHECK(reports(env.error(), NetworkError::ConflictingRules, "B"));
}

TEST_CASE("An unconfirmed return is replaced by a feasible forward route as a group", "[turn][pbs]") {
    auto fleet = arriving(corridor_turn(Permission::Allowed));
    fleet.on_edge(0, {-1., 0.});
    REQUIRE(proposal(fleet).routes.at("R1").route.edges.front() == "ba");
    const auto result = select_base(fleet);
    CHECK(result.proposals.at(0).routes.at("R1").route.edges.front() == "bc");
    REQUIRE(result.plans.size() == 1);
    CHECK(result.plans.front().base_end > 1);
    CHECK(result.plans.front().edges.at(1) == "bc");
}

TEST_CASE("A junction needs express permission to reverse from an existing boundary", "[turn][junction]") {
    for (auto rule : {Permission::Automatic, Permission::Allowed, Permission::Forbidden}) {
        auto map = corridor_turn(rule);
        map.nodes.push_back({"S", {0, -4}});
        map.edges.push_back({"sb", "S", "B"});
        auto fleet = arriving(std::move(map));
        REQUIRE(fleet.environment.network().nodes.at("B").junction);
        const auto plan = choice(fleet);
        REQUIRE(plan.base_end > 1);
        CHECK(plan.edges[1] == (rule == Permission::Allowed ? "ba" : "bc"));
    }
}

TEST_CASE("A possible extension survives an incompatible proposal until reconciliation", "[turn]") {
    auto fleet = arriving(corridor_turn(Permission::Allowed));
    fleet.execution().pending_extension = PendingExtension{"sent", 2};
    const auto result = select_base(fleet);
    const auto& plan = result.plans.front();
    CHECK(plan.reason == FlowReason::PendingCommand);
    CHECK(plan.required.empty());
    CHECK(plan.edges == fleet.execution().edges);
    const auto& route = result.reservations.robots.at("R1").route;
    REQUIRE(route);
    REQUIRE(route->pending);
    CHECK(route->pending->end_visit == 2);
}

TEST_CASE("Rechecking a rejected turn uses the remaining group budget without a previous suffix", "[turn][pbs]") {
    auto fleet = arriving(corridor_turn(Permission::Allowed));
    fleet.execution().edges.resize(1);
    fleet.on_edge(0, {-1., 0.});
    const auto limited = select_base(fleet, {}, 1);
    CHECK(limited.proposals.at(0).branches == 1);
    CHECK(limited.proposals.at(0).limited);
    CHECK(limited.plans.front().required.empty());
    CHECK(limited.plans.front().reason == FlowReason::Opposing);
    const auto full = select_base(fleet, {}, 2);
    CHECK(full.proposals.at(0).branches == 2);
    CHECK(full.plans.front().base_end > 1);
    REQUIRE(full.plans.front().edges.size() > 1);
    CHECK(full.plans.front().edges[1] == "bc");
}

TEST_CASE("A failed alternative keeps the inbound base and reports why it cannot grow", "[turn][pbs]") {
    auto fleet = arriving(corridor_turn(Permission::Allowed));
    fleet.on_edge(0, {-1., 0.});
    fleet.add_idle("R2", "C", {4, 0});
    const auto plan = choice(fleet);
    CHECK(plan.reason == FlowReason::Opposing);
    CHECK(plan.base_end == 1);
    CHECK(plan.required.empty());
    CHECK(plan.edges == fleet.execution().edges);
}

TEST_CASE("A return preserves the direction of other holders until the section clears", "[turn][flow]") {
    auto map = corridor();
    map.nodes[4].rules.u_turn = Permission::Allowed;
    FlowFixture fleet(map);
    fleet.set_path("R1", "C", {"CD", "DE", "ED", "DC"}, 2);
    fleet.at_node(2);
    REQUIRE(fleet.limit("R1").through == 4);
    fleet.route("R2", 0, 3, 1);
    const auto flow = fleet.flow();
    CHECK(flow.sections.at(0).holders.size() == 2);
    CHECK(flow.limits.at("R1").through == 2);
    CHECK(flow.limits.at("R1").reason == FlowReason::Opposing);
}

TEST_CASE("A rejected turn does not alter an independent group's decision", "[turn][pbs]") {
    auto map = corridor_turn(Permission::Allowed);
    map.nodes.push_back({"X", {0, 10}});
    map.nodes.push_back({"Y", {5, 10}});
    map.edges.push_back({"xy", "X", "Y"});
    auto fleet = arriving(std::move(map));
    fleet.on_edge(0, {-1., 0.});
    fleet.set_path("R2", "X", {"xy"}, 0);
    request_move(fleet, "R2", "Y");
    auto result = select_base(fleet);
    REQUIRE(result.proposals.size() == 2);
    CHECK(result.proposals[0].branches == 3);
    CHECK(result.proposals[1].branches == 1);
    REQUIRE(result.plans.size() == 2);
    CHECK(result.plans[0].base_end > 1);
    CHECK(result.plans[1].base_end == 1);
    CHECK(result.plans[1].edges == std::vector<std::string>{"xy"});
}

TEST_CASE("The default switching margin requires a gain strictly above one second", "[turn][pbs]") {
    for (const int gain : {999, 1000, 1001}) {
        CAPTURE(gain);
        const auto y = gain / 2000.;
        SippFixture fleet({.nodes = {{"A", {0, 0}}, {"D", {6, 0}}, {"C", {0, y}}},
                           .edges = {{"ad", "A", "D"}, {"ac", "A", "C"}, {"cd", "C", "D", {{6, y}}}}});
        fleet.set_path("R1", "A", {"ac", "cd"}, 0);
        request_move(fleet, "R1", "D");
        const auto group = proposal(fleet);
        CHECK(group.routes.at("R1").route.edges.front() == (gain > 1000 ? "ad" : "ac"));
        CHECK(group.cost.total_loss == (gain > 1000 ? 0ms : Milliseconds{gain}));
    }
}

} // namespace
} // namespace traffic_planning_core::test
