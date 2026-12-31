#include "AssignmentFixture.hpp"

#include <utility>

namespace fleet_control::planning::assignment_test {
namespace {

MapPlanningContext& paired(PlanningRegistry& registry) {
    auto& map = parallel(registry);
    const auto selected = choose(map);
    const auto pairs = proposed(selected);
    REQUIRE(map.apply_assignments(selected, fixture::arrival, pairs).value().bindings.size() == 2);
    return map;
}

Calculation interrupted(MapPlanningContext& map) {
    const auto original = map.begin(fixture::context).value();
    auto old = original->assess({256});
    place(map, "R8", "B");
    fails_with(map.finish(std::move(old), 2s), MapFailure::OutdatedResult);
    REQUIRE(map.needs_validation());
    return map.begin_validation(fixture::context).value();
}

TEST_CASE("A map keeps an independent schedule without applying an outdated planning state") {
    PlanningRegistry registry;
    auto& map = paired(registry);
    const auto prior = map.state();
    const auto check = interrupted(map);
    REQUIRE(check->to_validate);
    REQUIRE(check->inputs.traffic.robots.size() == 3);
    CHECK_FALSE(map.needs_validation());
    map.finish(check->assess({256}), 2s).value();
    const auto validated = map.validated_movements();
    REQUIRE(validated);
    CHECK(validated->source == check->to_validate->result().source);
    CHECK(validated->checked_on == check->id());
    CHECK(validated->deferred.at("R6") == traffic::DecisionIssue::NewConflict);
    REQUIRE(validated->schedules.size() == 1);
    CHECK(validated->schedules.front().routes.contains("R7"));
    CHECK(validated->grants.empty());
    CHECK(map.state() == prior);
    CHECK_FALSE(map.movement_review());
    CHECK(map.needs_review());
    fails_with(map.begin_validation(fixture::context), MapFailure::OutdatedResult);
    const auto next = map.begin(fixture::context).value();
    CHECK_FALSE(map.validated_movements());
    CHECK_FALSE(next->to_validate);
    map.finish(next->assess({256}), 2s).value();
    CHECK(map.state().last_applied == next->id());
    CHECK(map.state().reservations.robots.contains("R8"));
    CHECK(map.state().commands.empty());
}

TEST_CASE("A second change during validation schedules a fresh pass without a validation loop") {
    PlanningRegistry registry;
    auto& map = paired(registry);
    const auto check = interrupted(map);
    auto result = check->assess({256});
    place(map, "R9", "D");
    fails_with(map.finish(std::move(result), 2s), MapFailure::OutdatedResult);
    CHECK_FALSE(map.needs_validation());
    CHECK_FALSE(map.validated_movements());
    CHECK(map.needs_review());
    CHECK(review(map)->inputs.traffic.robots.size() == 4);
}

TEST_CASE("An independent schedule becomes unavailable when its own input changes") {
    PlanningRegistry registry;
    auto& map = paired(registry);
    const auto check = interrupted(map);
    map.finish(check->assess({256}), 2s).value();
    REQUIRE(map.validated_movements());
    place(map, "R9", "D");
    CHECK_FALSE(map.validated_movements());
    CHECK(map.needs_review());
}

TEST_CASE("A temporary loss of access cannot disappear between two snapshots") {
    PlanningRegistry registry;
    auto& map = paired(registry);
    const auto work = map.begin(fixture::context).value();
    map.set_access("R6", {mission::Availability::Unavailable, "LOCKED", {}}).value();
    map.set_access("R6", fixture::available()).value();
    fails_with(map.finish(work->assess({256}), 2s), MapFailure::OutdatedResult);
    auto settings = fixture::context;
    settings.clock.elapsed += 20ms;
    const auto check = map.begin_validation(settings).value();
    map.finish(check->assess({256}), settings.clock.elapsed).value();
    const auto validated = map.validated_movements();
    REQUIRE(validated);
    CHECK(validated->deferred.at("R6") == traffic::DecisionIssue::ChangedParticipant);
    REQUIRE(validated->schedules.size() == 1);
    CHECK(validated->schedules.front().routes.contains("R7"));
}

TEST_CASE("Replacement and expired inputs cannot publish a checked schedule") {
    PlanningRegistry registry;
    auto& map = paired(registry);
    SECTION("new environment takes precedence") {
        const auto work = map.begin(fixture::context).value();
        map.stage(prepare(revision)).value();
        fails_with(map.finish(work->assess({256}), 2s), MapFailure::OutdatedResult);
        CHECK(map.has_replacement());
    }
    SECTION("observations expire while the worker is running") {
        const auto check = interrupted(map);
        fails_with(map.finish(check->assess({256}), 3s), MapFailure::UnverifiedProtection);
    }
    CHECK_FALSE(map.needs_validation());
    CHECK_FALSE(map.validated_movements());
    CHECK(map.needs_review());
}

TEST_CASE("Validation cannot cross two map owners with identical snapshot numbers") {
    PlanningRegistry first;
    PlanningRegistry second;
    auto& a = paired(first);
    auto& b = paired(second);
    const auto one = interrupted(a);
    const auto two = interrupted(b);
    REQUIRE(one->id() == two->id());
    fails_with(a.finish(two->assess({256}), 2s), MapFailure::OutdatedResult);
    CHECK(a.running());
    CHECK_FALSE(a.validated_movements());
    a.finish(one->assess({256}), 2s).value();
    CHECK(a.validated_movements());
}

} // namespace
} // namespace fleet_control::planning::assignment_test
