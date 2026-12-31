#include "MapFixture.hpp"
#include "planning/environment/MapAdapter.hpp"

#include <nlohmann/json.hpp>

namespace fleet_control::planning::maps_test {
namespace {

bool protects_lane(const traffic::RobotReservations& record, std::size_t index) {
    for (const auto& claim : record.committed) {
        for (const auto& use : claim.space.resources) {
            const auto* lane = std::get_if<traffic::LaneUse>(&use);
            if (lane && lane->index == index) return true;
        }
    }
    return false;
}

TEST_CASE("A rebuilt map retains an active base using the new physical lane numbers") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    const auto move = driving(floor);
    const auto old = review(floor);
    const auto prior = floor.state();
    const auto lane = floor.environment().network().edges.at("ab").lane;
    REQUIRE(protects_lane(prior.reservations.robots.at("R6"), lane));

    auto map = roads();
    map.nodes.push_back({"X", {0, 10}});
    map.nodes.push_back({"Y", {4, 10}});
    map.edges.push_back({"00", "X", "Y", {}, 1.});
    REQUIRE(floor.stage(prepare(updated, map)).has_value());
    const auto work = floor.begin_replacement(fixture::context).value();
    CHECK(floor.environment().id == original);
    CHECK(floor.state() == prior);
    CHECK_FALSE(work->prior->last_applied);
    CHECK(work->inputs.traffic.executions.front().id.environment == updated);
    const auto new_lane = work->environment->network().edges.at("ab").lane;
    REQUIRE(lane != new_lane);
    REQUIRE(floor.finish(work->assess({256}), 2s).has_value());
    CHECK(floor.environment().id == updated);
    CHECK_FALSE(floor.has_replacement());
    CHECK(floor.current(work->id()));
    CHECK_FALSE(floor.current(old->id()));
    CHECK(old->environment->id == original);
    const auto& record = floor.state().reservations.robots.at("R6");
    REQUIRE(record.route);
    CHECK(record.route->base_end == move.issued.base_end);
    CHECK(record.route->edges == move.issued.edges);
    CHECK(record.route->execution.environment == updated);
    CHECK(protects_lane(record, new_lane));
    CHECK_FALSE(protects_lane(record, lane));
    CHECK(review(floor)->inputs.traffic.executions.front().id.environment == updated);
}

TEST_CASE("A new revision invalidates estimates even if the editor map version has not changed") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    snapshots::MissionQueue queue;
    auto& request = queue.missions.emplace_back();
    request.mission_id = "M";
    request.requirements.steps = {{"pickup", {{"B", {}}}, {}, {}}};
    floor.set_queue(queue);
    const auto old = review(floor);
    const auto batch = PlanningCoordinator{}.prepare_candidates(old->inputs.assignments, old->id(), {}).value();
    REQUIRE(floor.current(batch.traffic_source));
    REQUIRE(floor.stage(prepare(revision)).has_value());
    CHECK_FALSE(floor.current(batch.traffic_source));
    const auto next = floor.begin_replacement(fixture::context).value();
    REQUIRE(floor.finish(next->assess({256}), 2s).has_value());
    CHECK(next->inputs.assignments.id.map_version == old->inputs.assignments.id.map_version);
    CHECK(next->inputs.assignments.id.sequence > old->inputs.assignments.id.sequence);
    CHECK(next->inputs.assignments.missions.front().mission_id == "M");
    CHECK_FALSE(floor.current(batch.traffic_source));
    CHECK(floor.current(next->id()));
}

TEST_CASE("A change to the issued road prevents switching and leaves an independent map usable") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    driving(floor);
    review(floor);
    auto& annex = add(registry, {"annex", 1, 1});
    park(annex);
    const auto prior = floor.state();
    auto map = roads();
    SECTION("road removed") { map.edges.erase(map.edges.begin()); }
    SECTION("road moved") { map.edges.front().shape = {{2., 0.4}}; }
    SECTION("end node moved") { map.nodes[1].position.x = 5.; }
    SECTION("road reversed") { std::swap(map.edges.front().from, map.edges.front().to); }
    SECTION("new speed limit") { map.edges.front().max_speed = 0.25; }
    SECTION("passage reclassified") { map.edges.front().passage_id = "north"; }
    SECTION("same roads under a different corridor rule") {
        map.sections.push_back({"corridor", {"ab", "bc"}, traffic::TrafficMode::Exclusive});
    }
    REQUIRE(floor.stage(prepare(updated, map)).has_value());
    fails_with(floor.begin_replacement(fixture::context), MapFailure::IncompatibleRoute);
    CHECK(floor.state() == prior);
    CHECK(floor.environment().id == original);
    CHECK_FALSE(floor.running());
    CHECK(floor.has_replacement());
    CHECK_FALSE(floor.discard_replacement(revision));
    REQUIRE(floor.discard_replacement(updated));
    CHECK(review(floor)->id().environment == original);
    CHECK(review(annex)->id().environment.map_id == "annex");
}

TEST_CASE("Failed map preparation cannot displace the current network or a pending revision") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    review(floor);
    const auto prior = floor.state();
    REQUIRE(floor.stage(prepare(revision)).has_value());
    const auto broken = environment::prepare_map(updated, nlohmann::json::object());
    REQUIRE_FALSE(broken.has_value());
    fails_with(floor.stage(traffic::TrafficPlanner{}.prepare_environment(updated).value()),
               MapFailure::InvalidEnvironment);
    fails_with(floor.stage(prepare({"different", 7, 3})), MapFailure::WrongMap);
    fails_with(floor.stage(prepare(original)), MapFailure::OutdatedEnvironment);
    fails_with(floor.stage(prepare(revision)), MapFailure::OutdatedEnvironment);
    CHECK(floor.environment().id == original);
    CHECK(floor.state() == prior);
    const auto next = floor.begin_replacement(fixture::context).value();
    CHECK(next->id().environment == revision);
}

TEST_CASE("An update arriving during calculation blocks a late result without starting a second worker") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    const auto old = floor.begin(fixture::context).value();
    const auto reply = old->assess({256});
    REQUIRE(floor.stage(prepare(revision)).has_value());
    fails_with(floor.begin_replacement(fixture::context), MapFailure::Running);
    fails_with(floor.finish(reply, 2s), MapFailure::OutdatedResult);
    const auto middle = floor.begin_replacement(fixture::context).value();
    REQUIRE(floor.stage(prepare(updated)).has_value());
    fails_with(floor.finish(middle->assess({256}), 2s), MapFailure::OutdatedResult);
    const auto latest = floor.begin_replacement(fixture::context).value();
    REQUIRE(floor.finish(latest->assess({256}), 2s).has_value());
    fails_with(floor.finish(reply, 2s), MapFailure::OutdatedResult);
    CHECK(floor.current(latest->id()));
    CHECK(floor.environment().id == updated);
}

TEST_CASE("An unconfirmed extension is protected even when the candidate network looks identical") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    auto move = driving(floor);
    move.issued.edges.push_back("bc");
    move.issued.pending_extension = traffic::PendingExtension{"extend-1", 2};
    REQUIRE(floor.record_move(move).has_value());
    review(floor);
    const auto prior = floor.state();
    const auto& record = prior.reservations.robots.at("R6");
    REQUIRE(record.route);
    REQUIRE(record.route->pending);
    CHECK(record.route->edges == std::vector<std::string>{"ab", "bc"});
    CHECK(record.route->base_end == 1);
    CHECK(record.route->pending->command_id == "extend-1");
    CHECK(protects_lane(record, floor.environment().network().edges.at("bc").lane));
    REQUIRE(floor.stage(prepare(updated)).has_value());
    fails_with(floor.begin_replacement(fixture::context), MapFailure::PendingCommand);
    fails_with(floor.confirm_stop(move.issued.id), MapFailure::PendingCommand);
    move.issued.pending_extension.reset();
    fails_with(floor.record_move(move), MapFailure::WrongExecution);
    CHECK(floor.state() == prior);
    CHECK(floor.environment().id == original);
}

TEST_CASE("Neither a new robot position nor a timeout can activate an obsolete replacement assessment") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    review(floor);
    const auto prior = floor.state();
    REQUIRE(floor.stage(prepare(updated)).has_value());
    const auto candidate = floor.begin_replacement(fixture::context).value();
    const auto result = candidate->assess({256});
    SECTION("changed observation") {
        auto other = fixture::reading(11);
        other.facts.position.x = 0.05;
        publish(floor, other);
        fails_with(floor.finish(result, 2s), MapFailure::OutdatedResult);
    }
    SECTION("expired between calculation and activation") {
        fails_with(floor.finish(result, 2401ms), MapFailure::UnverifiedProtection);
    }
    SECTION("clock regression") {
        fails_with(floor.finish(result, 1999ms), MapFailure::InvalidTime);
    }
    CHECK(floor.state() == prior);
    CHECK(floor.environment().id == original);
    CHECK(floor.has_replacement());
    CHECK_FALSE(floor.running());
}

TEST_CASE("A new environment without an observed robot profile cannot drop the robot") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    review(floor);
    const auto prior = floor.state();
    REQUIRE(floor.stage(traffic::TrafficPlanner{}.prepare_environment(updated, roads()).value()).has_value());
    const auto result = floor.begin_replacement(fixture::context);
    REQUIRE_FALSE(result.has_value());
    CHECK(std::get<snapshots::Issue>(result.error().reason) == snapshots::Issue::WrongProfile);
    CHECK(floor.state() == prior);
    CHECK(floor.environment().id == original);
}

TEST_CASE("A replacement cannot activate if two freshly observed robots overlap") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    auto second = fixture::reading();
    second.robot.motion.robot_id = "R11";
    second.robot.assignment->robot_id = "R11";
    publish(floor, second);
    REQUIRE(floor.stage(prepare(updated)).has_value());
    const auto next = floor.begin_replacement(fixture::context).value();
    fails_with(floor.finish(next->assess({256}), 2s), MapFailure::ConflictingProtection);
    CHECK(floor.environment().id == original);
    CHECK_FALSE(floor.state().last_applied);
}

TEST_CASE("Load protection never rewrites the geometry of a previously applied State") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    review(floor);
    const auto saved = floor.state();
    const auto loaded = robot::prepare_robot(fixture::profile(), rt::loaded()).value();
    const auto expected = *loaded.motion.geometry->loads;
    fails_with(floor.begin_load_change("R6", {"invalid", {traffic::LoadFootprint{}}, {}}),
               MapFailure::UnconfirmedLoad);
    REQUIRE(floor.begin_load_change("R6", {"pick", expected, 0.5}).has_value());
    fails_with(floor.begin(fixture::context), MapFailure::AwaitingLoadState);
    CHECK(publish(floor, fixture::reading()) == snapshots::Change::Duplicate);
    fails_with(floor.begin(fixture::context), MapFailure::AwaitingLoadState);
    CHECK(floor.state() == saved);
    auto next = fixture::reading(11);
    next.robot = loaded;
    publish(floor, next);
    review(floor);
    REQUIRE(floor.confirm_load_change("R6", "pick", 2).has_value());
    fails_with(floor.begin(fixture::context), MapFailure::AwaitingLoadState);
    next.stamp.header_id = 12;
    publish(floor, next);
    CHECK(review(floor)->inputs.traffic.robots.front().geometry->pending_loads.empty());
}

TEST_CASE("A changed pending load and its speed limit survive a review and a map revision") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    auto loaded = fixture::reading();
    loaded.robot = robot::prepare_robot(fixture::profile(), rt::loaded()).value();
    publish(floor, loaded);
    REQUIRE(floor.begin_load_change("R6", {"drop", {}, {}}).has_value());
    fails_with(floor.begin_load_change("R6", {"drop-2", {}, {}}), MapFailure::PendingLoad);
    fails_with(floor.confirm_load_change("R6", "drop", 1), MapFailure::UnconfirmedLoad);
    publish(floor, fixture::reading(11));
    const auto before = review(floor);
    REQUIRE(before->inputs.traffic.robots.front().geometry->pending_loads.size() == 1);
    REQUIRE(floor.stage(prepare(revision)).has_value());
    const auto next = floor.begin_replacement(fixture::context).value();
    const auto& robot = next->inputs.traffic.robots.front();
    CHECK(robot.load_speed_limit_mps == 0.5);
    CHECK(robot.geometry->pending_loads == before->inputs.traffic.robots.front().geometry->pending_loads);
    CHECK(next->inputs.assignments.robots.front().availability == mission::Availability::Busy);
    REQUIRE(floor.finish(next->assess({256}), 2s).has_value());
    fails_with(floor.confirm_load_change("R6", "pick", 2), MapFailure::UnconfirmedLoad);
    fails_with(floor.confirm_load_change("R6", "drop", 1), MapFailure::UnconfirmedLoad);
    publish(floor, fixture::reading(12));
    REQUIRE(floor.confirm_load_change("R6", "drop", 3).has_value());
    const auto cleared = review(floor);
    CHECK(cleared->inputs.traffic.robots.front().geometry->pending_loads.empty());
    CHECK_FALSE(cleared->inputs.traffic.robots.front().load_speed_limit_mps);
}

TEST_CASE("Picking up a pallet retains the expected contour until a matching observation and confirmation") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    const auto loaded = robot::prepare_robot(fixture::profile(), rt::loaded()).value();
    const auto expected = *loaded.motion.geometry->loads;
    REQUIRE(floor.begin_load_change("R6", {"pick", expected, 0.5}).has_value());
    publish(floor, fixture::reading(11));
    fails_with(floor.confirm_load_change("R6", "pick", 2), MapFailure::UnconfirmedLoad);
    const auto work = review(floor);
    CHECK(work->inputs.traffic.robots.front().geometry->pending_loads == expected);
    CHECK(review(floor)->inputs.traffic.robots.front().geometry->pending_loads == expected);
    auto done = fixture::reading(12);
    done.robot = loaded;
    publish(floor, done);
    REQUIRE(floor.confirm_load_change("R6", "pick", 3).has_value());
    const auto fresh = review(floor);
    CHECK(fresh->inputs.traffic.robots.front().geometry->pending_loads.empty());
    CHECK(fresh->inputs.traffic.robots.front().geometry->loads == expected);
}

TEST_CASE("A hold included in the first assessment does not require another State for an unchanged review") {
    PlanningRegistry registry;
    auto& floor = add(registry);
    park(floor);
    const auto loaded = robot::prepare_robot(fixture::profile(), rt::loaded()).value();
    const auto expected = *loaded.motion.geometry->loads;
    REQUIRE(floor.begin_load_change("R6", {"pick", expected, 0.5}).has_value());
    const auto first = review(floor);
    const auto second = review(floor);
    CHECK(first->inputs.traffic.robots.front().stationary == second->inputs.traffic.robots.front().stationary);
    CHECK(second->inputs.traffic.robots.front().geometry->pending_loads == expected);
}

} // namespace
} // namespace fleet_control::planning::maps_test
