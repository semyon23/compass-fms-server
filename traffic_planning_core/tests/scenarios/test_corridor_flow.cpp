#include "../support/CycleFixture.hpp"
#include "../support/FlowFixture.hpp"

#include <catch2/catch_test_macros.hpp>
#include <limits>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;

TEST_CASE("A section rejects a nonphysical minimum gap or zero capacity", "[flow]") {
    TrafficPlanner planner;
    auto map = corridor();
    for (const double gap : {-0.1, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        map.sections[0].minimum_gap_m = gap;
        const auto result = planner.prepare_environment({"plant", 1, 1}, map);
        REQUIRE_FALSE(result);
        CHECK(result.error().front().error == NetworkError::InvalidSection);
    }
    map.sections[0].minimum_gap_m = 0;
    map.sections[0].max_robots = 0;
    CHECK_FALSE(planner.prepare_environment({"plant", 1, 1}, map));
}

TEST_CASE("An automatically detected corridor permits compatible consecutive robots", "[flow]") {
    auto map = corridor();
    map.sections.clear();
    FlowFixture fleet(map);
    fleet.chain(3);
    const auto flow = fleet.flow();
    REQUIRE(flow.sections.size() == 1);
    CHECK(flow.sections[0].gaps.size() == 2);
    CHECK(flow.limits.at("R1").through == 6);
}

TEST_CASE("A ready opposing request closes new entries while incumbents can still exit", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 4, 8);
    fleet.route("Rear", 0, 3, 0);
    REQUIRE(fleet.limit("Rear").through == 3);
    fleet.route("West", 10, 7, 0);
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].phase == FlowPhase::Draining);
    CHECK(flow.sections[0].forward == true);
    CHECK(flow.memory.next_direction.at(0) == false);
    CHECK(flow.limits.at("R1").through == 4);
    CHECK(flow.limits.at("Rear").through == 0);
    CHECK(flow.limits.at("Rear").reason == FlowReason::Draining);
    CHECK(flow.limits.at("West").reason == FlowReason::Opposing);
}

TEST_CASE("An opposing approach starts waiting only at the confirmed entrance", "[flow][horizon]") {
    auto map = corridor();
    map.nodes.back().position = {60, 0}; // L to K is a 30 m approach outside the main corridor.
    FlowFixture fleet(map);
    fleet.route("R1", 4, 8);
    fleet.route("Rear", 0, 3, 0);
    fleet.route("West", 11, 7, 1);
    fleet.moving(2, 59., 1.);
    const AdmissionOptions policy{.horizon = BaseHorizon{8., 4., 200ms}};
    const CorridorEntry entry{"West", "order", "step", 2, "KJ"};
    const auto far = select_base(fleet, policy);
    CHECK(far.flow.sections[0].phase == FlowPhase::Forward);
    CHECK_FALSE(far.flow.memory.waiting_since.contains(entry));
    CHECK_FALSE(far.flow.memory.next_direction.contains(0));
    CHECK(choice(fleet, "Rear", policy).base_end == 3);
    complete(fleet, far, CommandOutcome::NotIssued);

    SECTION("an early request alone does not close the opposite entrance") {
        fleet.tick(4200ms);
        fleet.moving(2, 36., 1.);
        fleet.snapshot.executions.back().observation->extension_requested = true;
        const auto early = select_base(fleet, policy);
        CHECK(early.flow.sections[0].phase == FlowPhase::Forward);
        CHECK_FALSE(early.flow.memory.waiting_since.contains(entry));
        CHECK(choice(fleet, "Rear", policy).base_end == 3);
        CHECK(choice(fleet, "West", policy).required.empty());
    }

    SECTION("an edge observation inside the threshold is not an arrival") {
        fleet.tick(32s);
        fleet.moving(2, 31., 1.);
        const auto near = select_base(fleet, policy);
        REQUIRE(near.motion.back().base_review->threshold_reached);
        CHECK(near.flow.sections[0].phase == FlowPhase::Forward);
        CHECK_FALSE(near.flow.memory.waiting_since.contains(entry));
        CHECK(choice(fleet, "Rear", policy).base_end == 3);
        complete(fleet, near, CommandOutcome::NotIssued);

        fleet.tick(33s);
        auto& state = *fleet.snapshot.executions.back().observation;
        state.visit = 1;
        state.node_id = fleet.snapshot.robots.back().node_id = "K";
        state.edge_id.reset();
        state.position.reset();
        state.speed_mps.reset();
        const auto arrived = select_base(fleet, policy);
        CHECK(arrived.flow.sections[0].phase == FlowPhase::Draining);
        CHECK(arrived.flow.memory.next_direction.at(0) == false);
        CHECK(arrived.flow.memory.waiting_since.at(entry) == 33s);
        CHECK(choice(fleet, "Rear", policy).base_end == 0);
    }

    SECTION("a pending entrance is protected even on a distant approach") {
        fleet.tick(4200ms);
        fleet.snapshot.executions.back().pending_extension = PendingExtension{"may-enter", 2};
        const auto pending = select_base(fleet, policy);
        CHECK(pending.flow.sections[0].phase == FlowPhase::Blocked);
        CHECK(choice(fleet, "Rear", policy).base_end == 0);
    }
}

TEST_CASE("An unavailable opponent cannot close the gate for a ready follower", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 4, 8);
    fleet.route("Rear", 0, 2, 0);
    fleet.route("West", 10, 7, 0);
    fleet.snapshot.executions.back().observation->status = MotionStatus::Waiting;
    CHECK(fleet.main().phase == FlowPhase::Forward);
    CHECK(fleet.limit("Rear").through == 2);
}

TEST_CASE("A lateral merge cannot bypass a closed corridor entrance", "[flow]") {
    FlowFixture fleet(corridor(true));
    fleet.route("R1", 6, 8);
    fleet.set_path("Side", "X", {"XD", "DE"}, 0);
    CHECK(fleet.limit("Side").through == 2);
    fleet.route("West", 10, 7, 0);
    CHECK(fleet.limit("Side").through == 0);
    CHECK(fleet.limit("Side").reason == FlowReason::Draining);
}

TEST_CASE("A pending lateral entry occupies the junction before its direction is confirmed", "[flow]") {
    FlowFixture fleet(corridor(true));
    fleet.route("R1", 10, 8, 0);
    fleet.set_path("Side", "X", {"XD", "DE"}, 0);
    fleet.snapshot.executions[1].pending_extension = PendingExtension{"side", 1};
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].holders == std::vector<std::string>{"Side"});
    CHECK(flow.limits.at("R1").through == 0);
    CHECK(flow.limits.at("Side").reason == FlowReason::PendingCommand);
}

TEST_CASE("A pending through command locks the direction until explicit rejection", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 2, 0);
    fleet.route("West", 10, 8, 0);
    fleet.execution().pending_extension = PendingExtension{"entry", 1};
    CHECK(fleet.main().phase == FlowPhase::Draining);
    fleet.accept();
    fleet.tick(4200ms);
    fleet.execution().pending_extension.reset();
    CHECK(fleet.limit("West").through == 0);
    CHECK(fleet.limit("R1").reason == FlowReason::PendingCommand);
    fleet.execution().rejected_extension_id = "entry";
    CHECK(fleet.limit("West").through == 2);
    CHECK(fleet.limit("R1").through == 0);
}

TEST_CASE("The last loaded tail holds direction while leaving on the next section", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 9, 11, 2);
    fleet.route("West", 8, 6, 0);
    fleet.robot().geometry = loaded_robot();
    fleet.on_edge(1, {30.6, 0}, 0.4);
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("West").through == 0);
    fleet.accept();
    fleet.tick(4200ms);
    fleet.on_edge(1, {31.1, 0}, 0.4);
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].phase == FlowPhase::Free);
    CHECK(flow.sections[0].forward == false);
    CHECK(flow.sections[0].entries == std::vector<std::string>{"West"});
    CHECK(flow.limits.at("West").through == 2);
}

TEST_CASE("Retiring an order at the endpoint cannot clear its remaining footprint", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 9, 10);
    fleet.route("West", 8, 6, 0);
    fleet.at_node(1);
    fleet.accept();
    fleet.snapshot.retired.push_back(fleet.execution().id);
    fleet.snapshot.executions.erase(fleet.snapshot.executions.begin());
    fleet.tick(4300ms);
    fleet.robot().stationary = StationaryObservation{11, 4300ms, 500ms, {30, 0}};
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("West").through == 0);
    fleet.accept();
    fleet.tick(4600ms);
    fleet.robot().node_id = "L";
    fleet.robot().stationary = StationaryObservation{12, 4600ms, 500ms, {33, 0}};
    CHECK(fleet.limit("West").through == 2);
}

TEST_CASE("New arrivals cannot steal the opposite turn when the last incumbent exits", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 9, 11, 2);
    fleet.route("West", 8, 6, 0);
    fleet.accept();
    fleet.tick(4200ms);
    fleet.route("A", 0, 1, 0);
    fleet.route("B", 2, 3, 0);
    fleet.accept();
    fleet.tick(4300ms);
    fleet.on_edge(1, {31.5, 0}, 0.5);
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].forward == false);
    CHECK(flow.limits.at("West").through == 2);
    CHECK(flow.limits.at("A").through == 0);
    CHECK(flow.limits.at("B").through == 0);
    CHECK(flow.memory.waiting_since.at({"West", "order", "step", 1, "IH"}) == 4s);
}

TEST_CASE("Cancelling the last opposing intent reopens the current direction", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 4, 8);
    fleet.route("Rear", 0, 3, 0);
    fleet.route("West", 10, 7, 0);
    fleet.accept();
    fleet.tick(4100ms);
    fleet.snapshot.executions.back().edges.clear();
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].phase == FlowPhase::Forward);
    CHECK(flow.limits.at("Rear").through == 3);
    CHECK(flow.memory.next_direction.empty());
    CHECK(flow.memory.waiting_since.size() == 1);
}

TEST_CASE("An exclusive section counts an issued entrance before actual travel", "[flow]") {
    auto map = corridor();
    map.sections.front().mode = TrafficMode::Exclusive;
    FlowFixture fleet(map);
    fleet.route("R1", 5, 8);
    fleet.route("Rear", 0, 3, 0);
    CHECK(fleet.limit("Rear").reason == FlowReason::Capacity);
    CHECK(fleet.limit("R1").through == 3);
}

TEST_CASE("Capacity counts each incumbent and each selected candidate once", "[flow]") {
    auto map = corridor();
    map.sections[0].max_robots = 2;
    FlowFixture fleet(map);
    fleet.route("R1", 7, 10);
    fleet.route("Z", 4, 6, 0);
    fleet.route("A", 0, 3, 0);
    const auto flow = fleet.flow();
    CHECK(flow.sections[0].entries == std::vector<std::string>{"Z"});
    CHECK(flow.limits.at("Z").through == 2);
    CHECK(flow.limits.at("A").reason == FlowReason::Capacity);
    CHECK(flow.limits.at("A").through == 0);
}

TEST_CASE("Inconsistent issued directions never become two compatible flows", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 2);
    fleet.route("West", 10, 8);
    const auto result = fleet.plan().value();
    CHECK(result.flow.sections[0].phase == FlowPhase::Blocked);
    CHECK_FALSE(result.flow.sections[0].forward);
    for (const auto& [id, limit] : result.flow.limits) {
        CHECK_FALSE(limit.through);
        CHECK(limit.reason == FlowReason::InconsistentFlow);
        CHECK(result.reservations.robots.at(id).route->base_end == 1);
    }
}

TEST_CASE("A planned reversal needs a separate direction review after reaching the turn", "[flow]") {
    FlowFixture fleet;
    fleet.set_path("R1", "A", {"AB", "BC", "CB"}, 0);
    CHECK(fleet.limit("R1").through == 2);
    CHECK(fleet.limit("R1").reason == FlowReason::Opposing);
}

TEST_CASE("A candidate cannot stop at a forbidden intermediate node to fit behind a leader", "[flow]") {
    auto map = corridor();
    map.nodes[1].rules.stop = Permission::Forbidden;
    FlowFixture fleet(map);
    fleet.route("R1", 2, 4);
    fleet.route("Rear", 0, 3, 0);
    CHECK(fleet.limit("Rear").through == 0);
    CHECK(fleet.main().entries.empty());
}

TEST_CASE("A conflict area cannot be used as the convoy holding point", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 2, 0);
    fleet.snapshot.conflict_zones["crossing"] = rectangle(5., -2., 7., 2.);
    CHECK(fleet.limit("R1").through == 1);
}

TEST_CASE("A rejected feedback cycle cannot consume or age a direction change", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 4, 6);
    fleet.route("West", 10, 8, 0);
    const auto result = fleet.plan().value();
    CHECK(fleet.state.flow == FlowMemory{});
    const auto discarded = fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Discarded});
    REQUIRE(discarded);
    CHECK(*discarded == fleet.state);
    fleet.accept();
    CHECK(fleet.state.flow == result.flow.memory);
    CHECK(fleet.planner.apply_feedback(fleet.state, result, {result.source, ApplicationStatus::Applied}) == fleet.state);
}

TEST_CASE("An unresolved issued approach holds its place even if omitted from the snapshot", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 2);
    fleet.route("West", 10, 8, 0);
    fleet.accept();
    fleet.snapshot.executions.erase(fleet.snapshot.executions.begin());
    fleet.snapshot.robots.erase(fleet.snapshot.robots.begin());
    fleet.tick(8s);
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("West").through == 0);
}

TEST_CASE("The stricter minimum gap applies to both sides of adjacent sections", "[flow]") {
    for (const bool first : {true, false}) {
        NetworkDefinition map{.nodes = {{"A", {0, 0}}, {"B", {6, 0}}, {"C", {9, 1}}, {"D", {3, 1}}},
                              .edges = {{"AB", "A", "B"}, {"CD", "C", "D"}},
                              .sections = {{"one", {"AB"}, TrafficMode::SameDirection, first ? 0.6 : 0.},
                                           {"two", {"CD"}, TrafficMode::SameDirection, first ? 0. : 0.6}}};
        FlowFixture fleet(map);
        fleet.route("R1", 0, 1, 0);
        fleet.route("R2", 2, 3, 0);
        const auto flow = fleet.flow();
        CHECK(flow.limits.at("R1").through == 1);
        CHECK(flow.limits.at("R2").through == 0);
        CHECK(flow.limits.at("R2").reason == FlowReason::Spacing);
    }
}

TEST_CASE("A reverse demand at a lateral merge closes the main entrance too", "[flow]") {
    FlowFixture fleet(corridor(true));
    fleet.route("R1", 5, 8);
    fleet.route("Rear", 0, 1, 0);
    fleet.set_path("Side", "X", {"XD", "DC"}, 0);
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("Rear").through == 0);
    CHECK(fleet.limit("Side").through == 0);
}

TEST_CASE("An issued stop inside a conflict zone needs review before extension", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 0, 3);
    fleet.snapshot.conflict_zones["crossing"] = rectangle(2., -2., 4., 2.);
    CHECK_FALSE(fleet.limit("R1").through);
    CHECK(fleet.limit("R1").reason == FlowReason::UnsafeBase);
}

TEST_CASE("A missing observation between an issued entrance and retirement cannot hide the tail", "[flow]") {
    FlowFixture fleet;
    fleet.route("R1", 9, 10);
    fleet.route("West", 8, 6, 0);
    fleet.accept();
    fleet.snapshot.retired.push_back(fleet.execution().id);
    fleet.snapshot.executions.erase(fleet.snapshot.executions.begin());
    fleet.tick(8s);
    fleet.robot().node_id = "K";
    fleet.robot().stationary = StationaryObservation{11, 8s, 500ms, {30, 0}};
    CHECK(fleet.main().phase == FlowPhase::Draining);
    CHECK(fleet.limit("West").through == 0);
}

TEST_CASE("A robot already at a side merge can leave before an outside applicant", "[flow]") {
    FlowFixture fleet(corridor(true));
    fleet.route("R1", 10, 8, 0);
    fleet.set_path("Side", "X", {"XD", "DE"}, 1);
    CHECK(fleet.limit("Side").through == 2);
    CHECK(fleet.limit("R1").through == 0);
}

TEST_CASE("A transit point inside a chain is never a substitute for a holding node", "[flow]") {
    auto map = corridor();
    std::erase_if(map.edges, [](const auto& edge) { return edge.from > edge.to; });
    map.nodes[1].rules.usage = NodeUsage::Transit;
    FlowFixture fleet(map);
    fleet.route("R1", 2, 4);
    fleet.route("Rear", 0, 3, 0);
    CHECK(fleet.limit("Rear").through == 0);
    fleet.moving(0, 7.5, 0.3);
    CHECK(fleet.limit("Rear").through == 2);
}

TEST_CASE("A critical mission behind another vehicle cannot pass through its occupied lane", "[flow]") {
    SippFixture fleet(corridor());
    fleet.set_path("R1", "C", {"CD", "DE", "EF"}, 1);
    fleet.set_path("R2", "A", {"AB", "BC", "CD"}, 1);
    request_move(fleet, "R1", "F");
    request_move(fleet, "R2", "D");
    fleet.snapshot.movements[1].priority = MissionPriority::Critical;
    const auto result = coordinate(fleet).value();
    REQUIRE(result.flow.sections.front().gaps.size() == 1);
    CHECK(result.flow.sections.front().gaps.front().leader == "R1");
    CHECK(result.flow.limits.at("R2").through == 1);
    CHECK(result.reservations.robots.at("R1").route->base_end == 1);
}

TEST_CASE("A PBS wait keeps the second robot behind the current boundary", "[flow]") {
    auto fleet = pbs_crossing();
    const auto result = coordinate(fleet).value();
    REQUIRE_FALSE(result.proposals.at(0).order.empty());
    const auto& order = result.proposals[0].order.front();
    CHECK(result.flow.limits.at(order.before.robot_id).through == 1);
    CHECK(result.flow.limits.at(order.after.robot_id).through == 0);
    CHECK(result.flow.limits.at(order.after.robot_id).reason == FlowReason::ScheduledWait);
}

TEST_CASE("A different PBS suffix cannot open the abandoned continuation", "[flow]") {
    SippFixture fleet(detour());
    fleet.set_path("R1", "A", {"ac", "cd"}, 0);
    request_move(fleet, "R1", "D");
    const auto result = coordinate(fleet, 128, 0ms).value();
    REQUIRE(result.proposals[0].routes.at("R1").route.edges.front() == "ab");
    CHECK(result.flow.limits.at("R1").through == 0);
    CHECK(result.flow.limits.at("R1").reason == FlowReason::PlanChanged);
}

} // namespace
} // namespace traffic_planning_core::test
