#include "../support/CycleFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

// P — Q — H — I — J — A — B — C — D — E — F
//                         |
//                         O
// R1 и R2 выходят через B в O. R3 запрашивает въезд в P, R4 — через B.
NetworkDefinition approach(double distance_to_b = 3.) {
    NetworkDefinition map;
    SectionDefinition main{"main", {}, TrafficMode::SameDirection};
    const std::string points = "PQHIJABCDEF";
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto node = points.substr(i, 1);
        map.nodes.push_back({node, {node == "C" ? distance_to_b : 3. * i - 18., 0.}});
        if (!i) continue;
        const auto prev = points.substr(i - 1, 1);
        map.edges.push_back({prev + node, prev, node});
        map.edges.push_back({node + prev, node, prev});
        if (i <= points.find('B')) main.edges.push_back(prev + node);
    }
    map.nodes.push_back({"O", {0., 4.}});
    map.edges.push_back({"BO", "B", "O"});
    map.sections.push_back(std::move(main));
    return map;
}

const CorridorEntry west{"R4", "order", "step", 5, "BA"};
const AdmissionOptions by_node{.horizon = BaseHorizon{12., 4.}};

void arrive(FlowFixture& fleet, std::size_t index, std::size_t visit) {
    auto& path = fleet.snapshot.executions.at(index);
    auto& state = *path.observation;
    state.visit = visit;
    state.node_id = fleet.snapshot.robots.at(index).node_id =
        fleet.environment.network().edges.at(path.edges.at(visit - 1)).edge.to;
}

void queue(FlowFixture& fleet, std::size_t through) {
    fleet.set_path("R1", "J", {"JA", "AB", "BO"}, 1);
    fleet.set_path("R2", "H", {"HI", "IJ", "JA", "AB", "BO"}, 1);
    fleet.set_path("R3", "P", {"PQ"}, 0);
    fleet.set_path("R4", "F", {"FE", "ED", "DC", "CB", "BA", "AJ"}, through);
}

TEST_CASE("Only the confirmed approach stop closes the entrance to a convoy", "[flow][approach]") {
    FlowFixture fleet(approach());
    queue(fleet, 3);
    auto& state = *fleet.snapshot.executions.back().observation;
    state.extension_requested = true;
    for (std::size_t visit = 0; visit < 3; ++visit) {
        if (visit) arrive(fleet, 3, visit);
        fleet.tick(4s + visit * 3s);
        const auto result = select_base(fleet, by_node);
        CHECK(result.flow.sections[0].phase == FlowPhase::Forward);
        CHECK_FALSE(result.flow.memory.waiting_since.contains(west));
        CHECK(choice(fleet, "R3", by_node).base_end == 1);
        CHECK(choice(fleet, "R4", by_node).base_end == 3);
        complete(fleet, result, CommandOutcome::NotIssued);
    }

    fleet.tick(13s);
    arrive(fleet, 3, 3);
    state.extension_requested = false;
    const auto at_c = select_base(fleet, by_node);
    const auto& section = at_c.flow.sections[0];
    CHECK(section.phase == FlowPhase::Draining);
    CHECK(section.holders == std::vector<std::string>{"R1", "R2"});
    CHECK(at_c.flow.memory.waiting_since.at(west) == 13s);
    CHECK(choice(fleet, "R3", by_node).base_end == 0);
    CHECK(choice(fleet, "R4", by_node).base_end == 3);
    CHECK(choice(fleet, "R1", by_node).base_end == 3);
    complete(fleet, at_c, CommandOutcome::NotIssued);

    fleet.tick(14s);
    CHECK(select_base(fleet, by_node).flow.memory.waiting_since.at(west) == 13s);
}

TEST_CASE("An oncoming robot may approach without taking the convoy exit", "[flow][approach]") {
    FlowFixture fleet(approach());
    queue(fleet, 0);
    CHECK(choice(fleet, "R4", by_node).base_end == 3);
    CHECK(fleet.main().phase == FlowPhase::Forward);
    CHECK(fleet.limit("R4").through == 3);
    CHECK_FALSE(fleet.flow().memory.waiting_since.contains(west));
}

TEST_CASE("The waiting point leaves enough space for the actual convoy to exit", "[flow][approach]") {
    FlowFixture fleet(approach(1.2));
    queue(fleet, 0);
    CHECK(fleet.limit("R4").through == 3);

    SECTION("a larger required gap moves the stop back to D") {
        fleet.snapshot.minimum_robot_gap_m = 0.5;
    }
    SECTION("an overhanging load moves the stop back to D") {
        fleet.robot().geometry = loaded_robot();
        fleet.snapshot.minimum_robot_gap_m = 0.2;
    }
    CHECK(fleet.limit("R4").through == 2);
    fleet.snapshot.executions.back().base_end = 2;
    arrive(fleet, 3, 2);
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.flow().memory.waiting_since.contains(west));
}

TEST_CASE("A planned operation before entry does not close an opposing direction", "[flow][approach]") {
    FlowFixture fleet(approach());
    queue(fleet, 3);
    arrive(fleet, 3, 3);
    fleet.snapshot.executions.back().operations.push_back({"load", 4, 5s});
    CHECK(fleet.main().phase == FlowPhase::Forward);
    CHECK_FALSE(fleet.flow().memory.waiting_since.contains(west));
}

TEST_CASE("A queued approach keeps its turn until the last confirmed exit", "[flow][approach]") {
    auto map = approach();
    map.nodes.push_back({"S", {0., -4.}});
    map.edges.push_back({"BS", "B", "S"});
    FlowFixture fleet(map);
    queue(fleet, 3);
    auto& rear = fleet.snapshot.executions[1];
    rear.edges.back() = "BS";
    fleet.snapshot.robots[1].geometry = loaded_robot();
    arrive(fleet, 3, 3);
    fleet.execution().base_end = 3;
    REQUIRE(fleet.main().phase == FlowPhase::Draining);
    fleet.accept();

    fleet.tick(14s);
    arrive(fleet, 0, 3);
    rear.base_end = 5;
    const auto one_left = fleet.flow();
    CHECK(one_left.sections[0].holders == std::vector<std::string>{"R2"});
    CHECK(one_left.sections[0].phase == FlowPhase::Draining);
    CHECK(one_left.limits.at("R4").through == 3);
    fleet.accept();

    fleet.tick(26s);
    arrive(fleet, 1, 4);
    fleet.snapshot.robots[1].geometry->heading_rad = -quarter_turn_rad;
    rear.observation->position = Point{0., -.6};
    rear.observation->edge_id = "BS";
    rear.observation->status = MotionStatus::Moving;
    rear.observation->speed_mps = 1.;
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("R4").through == 3);
    fleet.accept();

    fleet.tick(30s);
    arrive(fleet, 1, 5);
    rear.observation->position.reset();
    rear.observation->edge_id.reset();
    rear.observation->speed_mps.reset();
    const auto free = fleet.flow();
    CHECK(free.sections[0].phase == FlowPhase::Free);
    CHECK(free.sections[0].forward == false);
    CHECK(free.memory.waiting_since.at(west) == 4s);
    CHECK(free.limits.at("R3").through == 0);
    CHECK(free.limits.at("R4").through == 6);

    SECTION("a separate obstacle still prevents issuing the first reverse base") {
        fleet.add_idle("Parked", "A", {-3., 0.});
        CHECK(choice(fleet, "R4", by_node).required.empty());
    }
}

TEST_CASE("An unconfirmed entrance keeps its rights until explicit rejection", "[flow][approach]") {
    FlowFixture fleet(approach());
    fleet.set_path("R1", "P", {"PQ"}, 0);
    fleet.set_path("R4", "C", {"CB", "BA", "AJ"}, 0);
    fleet.execution().pending_extension = PendingExtension{"possible-entry", 1};
    REQUIRE(fleet.main().phase == FlowPhase::Draining);
    fleet.accept();
    fleet.tick(4200ms);
    fleet.execution().pending_extension.reset();
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("R4").through == 0);
    fleet.accept();
    fleet.tick(4400ms);
    fleet.execution().rejected_extension_id = "possible-entry";
    CHECK(fleet.main().forward == false);
    CHECK(fleet.limit("R4").through == 3);
}

TEST_CASE("An unavailable approach does not drain an occupied corridor", "[flow][approach]") {
    FlowFixture fleet(approach());
    queue(fleet, 3);
    arrive(fleet, 3, 3);
    auto& approaching = fleet.snapshot.executions.back();
    auto& state = *approaching.observation;
    SECTION("wrong order") { state.execution.order_id = "old"; }
    SECTION("stale observation") { state.observed_at -= 501ms; }
    SECTION("no localization") { state.localized = false; }
    SECTION("lost connection") { state.connected = false; }
    SECTION("interrupted") { state.status = MotionStatus::Interrupted; }
    SECTION("an operation at the waiting point") { approaching.operations.push_back({"load", 3}); }
    SECTION("a command awaiting confirmation") { approaching.pending_extension = PendingExtension{"approach", 4}; }
    SECTION("an occupied approach") { approaching.surroundings->occupied.push_back(location(1.5).area); }
    SECTION("a separate blocked approach") { approaching.surroundings->first_blocked_edge = 3; }
    SECTION("the route no longer needs the corridor") { approaching.edges.resize(3); }
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].phase == FlowPhase::Forward);
    CHECK_FALSE(flow.memory.waiting_since.contains(west));
}

TEST_CASE("A queue cannot start at a previous visit of the same approach node", "[flow][approach]") {
    auto map = approach();
    map.nodes.push_back({"X", {6., 4.}});
    map.edges.push_back({"EX", "E", "X"});
    map.edges.push_back({"XD", "X", "D"});
    FlowFixture fleet(map);
    fleet.set_path("R1", "J", {"JA", "AB", "BO"}, 1);
    fleet.set_path("R4", "C", {"CD", "DE", "EX", "XD", "DC", "CB", "BA"}, 5);
    CHECK(fleet.main().phase == FlowPhase::Forward);
    arrive(fleet, 1, 5);
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.flow().memory.waiting_since.contains({"R4", "order", "step", 7, "BA"}));
}

TEST_CASE("No other stop is required between a confirmed approach and a distant entrance", "[flow][approach]") {
    auto map = approach();
    for (auto& node : map.nodes) {
        if (node.id == "C" || node.id == "D") node.rules.stop = Permission::Forbidden;
    }
    FlowFixture fleet(map);
    queue(fleet, 0);
    CHECK(fleet.limit("R4").through == 1);
    CHECK(fleet.main().phase == FlowPhase::Forward);
    fleet.snapshot.executions.back().base_end = 1;
    arrive(fleet, 3, 1);
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("R4").through == 1);
}

TEST_CASE("A convoy exit is kept clear even before the leader needs another base", "[flow][approach]") {
    FlowFixture fleet(approach(1.2));
    queue(fleet, 0);
    fleet.snapshot.minimum_robot_gap_m = 0.5;
    const AdmissionOptions policy{.horizon = BaseHorizon{12., 1., 200ms}};
    const auto result = select_base(fleet, policy);
    REQUIRE(result.flow.limits.at("R1").reason == FlowReason::BaseSufficient);
    CHECK(result.flow.limits.at("R4").through == 2);
    CHECK(choice(fleet, "R4", policy).base_end == 2);
}

TEST_CASE("A departing vehicle near the junction cannot reopen the entrance between convoy members", "[flow][approach]") {
    FlowFixture fleet(approach());
    queue(fleet, 3);
    fleet.execution().base_end = 3;
    arrive(fleet, 3, 3);
    REQUIRE(fleet.main().phase == FlowPhase::Draining);
    fleet.accept();

    // Хвост R1 сошёл с AB, но при повороте R4 ещё задевает его на BO.
    fleet.tick(11s);
    fleet.on_edge(2, {0., .6});
    fleet.robot().geometry->heading_rad = quarter_turn_rad;
    const auto result = select_base(fleet, by_node);
    const auto& section = result.flow.sections[0];
    REQUIRE(section.holders == std::vector<std::string>{"R2"});
    REQUIRE(result.blockers.at("R4").owner == "R1");
    REQUIRE(result.blockers.at("R4").requested_visit == 4);
    CHECK(section.phase == FlowPhase::Draining);
    CHECK(result.flow.memory.waiting_since.at(west) == 4s);
    CHECK(choice(fleet, "R3", by_node).required.empty());
    CHECK(choice(fleet, "R4", by_node).required.empty());
}

TEST_CASE("An unrelated parked robot on the approach does not create an early turn", "[flow][approach]") {
    FlowFixture fleet(approach());
    queue(fleet, 2);
    arrive(fleet, 3, 2);
    fleet.add_idle("Parked", "C", {3., 0.});
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].phase == FlowPhase::Forward);
    CHECK_FALSE(flow.memory.waiting_since.contains(west));
}

TEST_CASE("A waiting robot depends on the convoy and never on its own follower", "[flow][approach]") {
    FlowFixture fleet(approach());
    queue(fleet, 3);
    arrive(fleet, 3, 3);
    fleet.set_path("R5", "F", {"FE", "ED", "DC", "CB", "BA"}, 1);
    const auto result = fleet.plan().value();
    REQUIRE(result.flow.sections[0].phase == FlowPhase::Draining);
    CHECK(result.waiting.cycles.empty());
    const auto waits_for = [&](const std::string& id, const std::string& owner) {
        return std::ranges::any_of(result.waiting.dependencies, [&](const auto& wait) {
            return wait.waiting.robot_id == id && wait.owner == owner;
        });
    };
    CHECK_FALSE(waits_for("R4", "R5"));
    CHECK(waits_for("R4", "R1"));
    CHECK(waits_for("R4", "R2"));
    CHECK(waits_for("R5", "R4"));
}

} // namespace
} // namespace traffic_planning_core::test
