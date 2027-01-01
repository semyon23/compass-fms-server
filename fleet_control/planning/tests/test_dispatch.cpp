#include "RuntimeFixture.hpp"

#include <array>
#include <limits>
#include <thread>

namespace fleet_control::planning::assignment_test {
namespace {

constexpr traffic::BaseHorizon horizon{8., 4.};
const std::array r6{dispatch::Selection{"R6", "command-6"}};

std::shared_ptr<const dispatch::Offers> offers_for(MapPlanningContext& map) {
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(work->assess({256}), 2s).value();
    auto offers = map.command_offers();
    REQUIRE(offers);
    REQUIRE(offers->commands.contains("R6"));
    return offers;
}

TEST_CASE("Only selected commands reserve space and only the owner can hand each one off once") {
    PlanningRegistry registry{horizon};
    auto& map = parallel(registry);
    bind_selected(map, 2);
    review(map);
    CHECK_FALSE(map.command_offers());
    const auto offers = offers_for(map);
    REQUIRE(offers->commands.size() == 2);
    CHECK_FALSE(map.state().reservations.robots.at("R6").route);
    const auto tickets = map.install_commands(*offers, r6, 2s).value();
    REQUIRE(tickets.size() == 1);
    const auto& ticket = tickets.front();
    REQUIRE(ticket->command == offers->commands.at("R6"));
    CHECK(ticket->command->decision == traffic::Decision::Start);
    CHECK(ticket->command->next.id.order_id == "M1-s0");
    CHECK(ticket->command->released_nodes() == 2);
    const auto& records = map.state().reservations.robots;
    REQUIRE(records.at("R6").route);
    const auto route = *records.at("R6").route;
    CHECK(route.base_end == 0);
    REQUIRE(route.pending);
    CHECK(route.pending->end_visit == 1);
    CHECK(route.pending->command_id == "command-6");
    CHECK(records.at("R6").committed.size() == 2);
    CHECK_FALSE(records.at("R7").route);
    CHECK(map.state().last_feedback->commands->at("R7").outcome == traffic::CommandOutcome::NotIssued);
    CHECK_FALSE(map.command_offers());
    fails_with(map.install_commands(*offers, r6, 2s), MapFailure::OutdatedResult);
    const auto copy = std::make_shared<const dispatch::Reservation>(*ticket);
    fails_with(map.take_command(copy, 2s), MapFailure::InvalidCommand);
    map.take_command(ticket, 2s).value();
    fails_with(map.take_command(ticket, 2s), MapFailure::AlreadyHandedOff);
    fails_with(map.release_assignment("R6", map.binding("R6")->source), MapFailure::PendingCommand);
    const auto next = review(map);
    CHECK(next->holds.at("R6") == movement::Hold::PendingCommand);
    CHECK(next->inputs.traffic.executions.empty());
    REQUIRE(map.state().reservations.robots.at("R6").route);
    CHECK(map.state().reservations.robots.at("R6").route->pending == route.pending);
}

TEST_CASE("A bad selection never leaves half of a group installed") {
    PlanningRegistry registry{horizon};
    auto& map = parallel(registry);
    bind_selected(map, 2);
    const auto offers = offers_for(map);
    const auto before = map.state();
    std::array selection{r6.front(), dispatch::Selection{"R7", "command-7"}};
    SECTION("same command twice") { selection[1].command_id = selection[0].command_id; }
    SECTION("no command ID") { selection[1].command_id.clear(); }
    SECTION("same robot twice") { selection[1].robot_id = "R6"; }
    SECTION("not proposed") { selection[1].robot_id = "R8"; }
    fails_with(map.install_commands(*offers, selection, 2s), MapFailure::InvalidCommand);
    CHECK(map.state() == before);
    CHECK(map.command_offers() == offers);
    CHECK(map.install_commands(*offers, {}, 2s).value().empty());
    CHECK_FALSE(map.command_offers());
}

TEST_CASE("Installing an outdated or copied offer cannot create new rights") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    bind_selected(map);
    auto offers = offers_for(map);
    SECTION("state expires") {
        fails_with(map.install_commands(*offers, r6, 2401ms), MapFailure::OutdatedResult);
        CHECK(map.state().commands.empty());
        return;
    }
    SECTION("offer is copied") { offers = std::make_shared<const dispatch::Offers>(*offers); }
    SECTION("map replacement") { map.stage(prepare(updated)).value(); }
    SECTION("an obstacle arrives") { place(map, "R8", "B"); }
    SECTION("newer calculation") { review(map); }
    fails_with(map.install_commands(*offers, r6, 2s), MapFailure::OutdatedResult);
    CHECK(map.state().commands.empty());
}

TEST_CASE("A delayed dispatch keeps the pending route even when handoff becomes unsafe") {
    PlanningRegistry registry{horizon};
    auto& map = queued(registry);
    bind_selected(map);
    const auto offers = offers_for(map);
    auto ticket = map.install_commands(*offers, r6, 2s).value().front();
    auto now = 2000ms;
    SECTION("State expired while writing the journal") { now = 2401ms; }
    SECTION("an interruption was reported") {
        auto state = fixture::reading(11);
        state.facts.interrupted = true;
        publish(map, std::move(state));
    }
    SECTION("clock went backwards") { now = 1999ms; }
    fails_with(map.take_command(ticket, now), MapFailure::OutdatedResult);
    CHECK(map.state().reservations.robots.at("R6").route->pending->command_id == "command-6");
}

TEST_CASE("An independent grant installs against the new occupancy after revalidation") {
    PlanningRegistry registry{horizon};
    auto& map = parallel(registry);
    bind_selected(map, 2);
    const auto work = map.begin(fixture::context, dispatch::Mode::Prepare).value();
    auto result = work->assess({256});
    place(map, "R8", "B");
    fails_with(map.finish(std::move(result), 2s), MapFailure::OutdatedResult);
    CHECK_FALSE(map.command_offers());
    const auto check = map.begin_validation(fixture::context, dispatch::Mode::Prepare).value();
    map.finish(check->assess({256}), 2s).value();
    const auto offers = map.command_offers();
    REQUIRE(offers);
    CHECK(offers->source == work->id());
    CHECK(offers->checked_on == check->id());
    REQUIRE(offers->commands.size() == 1);
    CHECK(offers->commands.contains("R7"));
    const std::array selected{dispatch::Selection{"R7", "command-7"}};
    REQUIRE(map.install_commands(*offers, selected, 2s).value().size() == 1);
    CHECK(map.state().last_applied == check->id());
    const auto& records = map.state().reservations.robots;
    CHECK(records.at("R8").occupancy->confirmed);
    CHECK_FALSE(records.at("R6").route);
    CHECK(records.at("R7").route->pending->command_id == "command-7");
    CHECK(map.needs_review());
}

TEST_CASE("Continuation checks the immutable prefix and never wraps either counter") {
    PlanningRegistry registry{horizon};
    auto& map = add(registry);
    park(map);
    map.set_queue({{request("M", "C")}, {}});
    bind_selected(map);
    snapshots::Observation sample{fixture::reading(11), 2, 1900ms};
    auto move = fixture::drive(sample);
    move.issued.edges = {"ab", "bc"};
    sample.state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    publish(map, sample.state);
    map.record_move(move).value();
    (void)offers_for(map);
    auto plan = map.movement_review()->result().plans.front();
    REQUIRE(plan.decision == traffic::Decision::Extend);
    auto issue = dispatch::Issue::WrongRoute;
    SECTION("previous end changed") { move.issued.base_end = 2; }
    SECTION("route revision overflow") {
        plan.execution->revision = move.issued.id.revision = std::numeric_limits<std::uint32_t>::max();
        issue = dispatch::Issue::RevisionOverflow;
    }
    SECTION("order update overflow") {
        sample.state.facts.order_update = move.order_update = std::numeric_limits<std::uint32_t>::max();
        issue = dispatch::Issue::RevisionOverflow;
    }
    SECTION("missing speed") {
        plan.speed_limits_mps.clear();
        issue = dispatch::Issue::MissingSpeed;
    }
    SECTION("reroute before reaching the stitch node") {
        move.issued.edges.back() = "other";
        plan.decision = traffic::Decision::Reroute;
        issue = dispatch::Issue::WaitingForBoundary;
    }
    auto draft = dispatch::prepare(map.environment(), plan, *map.binding("R6"), {sample, fixture::available(), move}, .1);
    REQUIRE_FALSE(draft);
    CHECK(draft.error() == issue);
}

} // namespace
} // namespace fleet_control::planning::assignment_test

namespace fleet_control::planning::runtime::test {

TEST_CASE("Dispatch selection and handoff execute on the map owner after the worker finishes") {
    Control control;
    Assessment result;
    std::optional<MapResult<dispatch::Tickets>> installed;
    std::thread::id selected_on;
    auto runtime = control.start();
    register_map(runtime);
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    Assignment assignment;
    REQUIRE(runtime.post("floor", assign(assignment)));
    REQUIRE(control.until([&] { return assignment.has_value(); }));
    REQUIRE(assignment->value().bindings.size() == 1);
    auto request = assess(result);
    request.commands = CommandSelection{
        [&](const dispatch::Offers& offers) {
            selected_on = std::this_thread::get_id();
            if (!offers.commands.contains("R6")) return std::vector<dispatch::Selection>{};
            return std::vector{dispatch::Selection{"R6", "command"}};
        },
        [&](auto reply) { installed = std::move(reply); }
    };
    REQUIRE(runtime.post("floor", std::move(request)));
    REQUIRE(control.until([&] { return installed.has_value(); }));
    CHECK(selected_on == std::this_thread::get_id());
    REQUIRE(result->has_value());
    REQUIRE(installed->value().size() == 1);
    Assessment taken;
    REQUIRE(runtime.post("floor", Update{[&](MapPlanningContext& map) {
        taken = map.take_command(installed->value().front(), control.time.elapsed);
    }}));
    REQUIRE(control.until([&] { return taken.has_value(); }));
    CHECK(taken->has_value());
    CHECK(control.errors.empty());
}

TEST_CASE("An automatic map reviews installed rights without repeating the command") {
    Control control;
    std::vector<MapResult<>> reviews;
    std::vector<MapResult<dispatch::Tickets>> batches;
    Calculations operations;
    operations.assign = [](assignment::Work work) {
        return PlanningCoordinator{}.assign(std::move(work), assignment_test::frozen);
    };
    auto runtime = control.start(1, std::move(operations), 60s);
    AutomaticPlanning options{fixture::context, {256}, [&](auto result) { reviews.push_back(std::move(result)); }};
    std::vector<movement::Status> published;
    options.published = [&](const auto& status) { published.push_back(status); };
    options.missions = MissionSelection{assignment_test::policy, assignment_test::proposed,
                                       [](auto result) { (void)result.value(); }};
    options.commands = CommandSelection{
        [](const auto&) { return std::vector{dispatch::Selection{"R6", "send-once"}}; },
        [&](auto result) { batches.push_back(std::move(result)); }
    };
    REQUIRE(runtime.add(prepare(original), std::move(options)).has_value());
    REQUIRE(runtime.post("floor", Update{park}));
    REQUIRE(runtime.post("floor", Update{queue_mission}));
    REQUIRE(control.until([&] { return reviews.size() >= 3; }));
    REQUIRE(batches.size() == 1);
    REQUIRE(batches.front().value().size() == 1);
    REQUIRE_FALSE(published.empty());
    const auto& status = published.back();
    REQUIRE(status.source);
    CHECK(status.source->environment == original);
    REQUIRE(status.routes.size() == 1);
    CHECK(status.routes.front().edges.empty());
    CHECK(status.routes.front().planned_edges == std::vector<std::string>{"ab"});
    CHECK(reviews.back().has_value());
    const auto ticket = batches.front().value().front();
    const auto count = reviews.size();
    std::optional<MapResult<dispatch::Handling>> feedback;
    REQUIRE(runtime.post("floor", Update{[&](MapPlanningContext& map) {
        map.take_command(ticket, control.time.elapsed).value();
        feedback = map.report_command(ticket, dispatch::Delivery::Unknown, control.time.elapsed);
    }}));
    REQUIRE(control.until([&] { return feedback && reviews.size() > count; }));
    CHECK(feedback->value() == dispatch::Handling::Unknown);
    CHECK(reviews.back().has_value());
    CHECK(batches.size() == 1);
    CHECK(control.errors.empty());
}

TEST_CASE("An automatic map reviews the verified new Dispatch instance without another observation") {
    Control control;
    std::vector<MapResult<>> reviews;
    auto runtime = control.start(1, {}, 60s);
    AutomaticPlanning options{fixture::context, {256}, [&](auto result) { reviews.push_back(std::move(result)); }};
    REQUIRE(runtime.add(prepare(original), std::move(options)).has_value());
    REQUIRE(runtime.post("floor", Update{[&](MapPlanningContext& map) {
        const std::array roster{std::string{"R6"}};
        const auto tickets = map.restart("dispatch-2", roster, control.time.elapsed).value();
        auto state = fixture::reading(1);
        state.stamp.session = {"dispatch-2", 1};
        state.stamp.received_at = control.time.wall;
        map.stage_recovery(tickets.at("R6"), {state, recovery::Parked{}}, control.time, 500ms).value();
    }}));
    REQUIRE(control.until([&] { return reviews.size() >= 2; }));
    CHECK(reviews.at(0).has_value());
    CHECK(reviews.at(1).has_value());
    CHECK(control.errors.empty());
}

} // namespace fleet_control::planning::runtime::test
