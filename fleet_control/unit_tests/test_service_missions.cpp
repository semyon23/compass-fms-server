#include "assignment/ServiceSchedule.hpp"
#include "missions/MissionLifecycle.hpp"
#include "missions/MissionTrace.hpp"
#include "planning/tests/AssignmentFixture.hpp"
#include "unit_tests/MissionFixture.hpp"

#include <array>

namespace fleet_control::planning::service_test {
namespace {

using namespace assignment_test;
using Kind = traffic::StationKind;
using Type = mission::MissionType;
using Reason = service::Reason;

traffic::NetworkDefinition site(Kind kind, bool two_approaches = false) {
    auto graph = roads();
    graph.stations = {{"place", kind, {8., 1.}, {"C"}}};
    graph.edges.push_back({"cb", "C", "B", {}, 1.});
    if (two_approaches) {
        graph.nodes.push_back({"D", {0., 8.}});
        graph.nodes.push_back({"E", {8., 8.}});
        graph.edges.push_back({"de", "D", "E", {}, 1.});
        graph.edges.push_back({"ed", "E", "D", {}, 1.});
        graph.stations.front().approaches.push_back("E");
    }
    return graph;
}

struct Scenario {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    MissionCatalog catalog;
    service::ServiceSchedule schedule;
    compass_config::Automation settings;
    requirements::Stations rules;
    snapshots::SnapshotContext context{fixture::context};
    std::uint64_t revision{};

    explicit Scenario(traffic::NetworkDefinition graph = site(Kind::Parking)) {
        registry.add(prepare(original, std::move(graph))).value();
    }

    MapPlanningContext& map() { return *registry.find("floor"); }

    void state(std::string id = "R6", std::string node = "A", std::optional<double> percent = 70.,
               bool charging = false, bool actions = true) {
        const auto* before = map().observation(id);
        auto state = fixture::reading(before ? before->state.stamp.header_id + 1 : 1);
        state.stamp.received_at = context.clock.wall;
        state.facts.node_id = node;
        state.facts.position = map().environment().network().nodes.at(node).point.position;
        state.facts.charge_percent = percent;
        state.facts.charging_limits = fixture::profile().charging;
        state.facts.charging = charging;
        state.robot.motion.robot_id = state.robot.assignment->robot_id = id;
        if (actions) {
            auto& actions_supported = state.robot.assignment->capabilities.actions;
            actions_supported.push_back({"startCharging", mission::ActionScope::Node, {}});
            actions_supported.push_back({"stopCharging", mission::ActionScope::Instant, {}});
        }
        map().observe(std::move(state), context.clock, context.state_timeout).value();
        map().set_access(id, {mission::Availability::Ready, {}, {Type::Work, Type::Parking, Type::Charging,
                                                                  Type::ClearPath}}).value();
    }

    void advance(snapshots::Milliseconds delta) {
        context.clock.elapsed += delta;
        context.clock.wall += delta;
    }

    void configure() { schedule.configure(settings, ++revision); }

    void assess(dispatch::Mode mode = dispatch::Mode::Observe) {
        auto work = map().begin(context, mode).value();
        map().finish(work->assess({256}), context.clock.elapsed).value();
    }

    service::Search prepare_search() {
        configure();
        assess();
        return schedule.prepare(map(), context, rules, catalog).value();
    }

    std::vector<Mission> reserve() {
        auto search = prepare_search();
        const auto choices = search.run(policy, frozen).value();
        return schedule.reserve(map(), catalog, search, choices, context.clock).value();
    }

    assignment::ServiceGate gate() {
        return schedule.gate(map(), catalog, rules, [this] { return context.clock; });
    }

    Mission& bind_parking() {
        settings.auto_parking = true;
        state();
        auto jobs = reserve();
        REQUIRE(jobs.size() == 1);
        REQUIRE(catalog.accept(jobs.front()));
        const auto waiting = assignment::synchronize(map(), rules, catalog,
            [this](const auto& decisions) { return catalog.bind(decisions); }, gate());
        REQUIRE(waiting.empty());
        bind_selected(map());
        return *catalog.find(jobs.front().id);
    }

    void add_work() {
        auto job = mission_fixture::request("delivery", 3);
        job.steps = {{"B"}};
        job.step_states.resize(1);
        REQUIRE(catalog.accept(std::move(job)));
    }
};

TEST_CASE("Service creation defaults to off, including at the critical battery level") {
    Scenario s;
    s.state();
    CHECK(s.reserve().empty());
    s.advance(10ms);
    s.state("R6", "A", 10.);
    s.add_work();
    auto search = s.prepare_search();
    CHECK(search.input().waiting.at("R6") == Reason::Critical);
    CHECK(search.run(policy, frozen).value().proposals.empty());
    const auto& robots = search.input().frame.source->inputs.assignments.robots;
    REQUIRE(robots.front().allowed_mission_types.size() == 1);
    CHECK(robots.front().allowed_mission_types.front() == Type::Charging);
}

TEST_CASE("Repeated fresh State preserves continuous idle time and zero means immediate parking") {
    Scenario s;
    s.settings.auto_parking = true;
    s.settings.parking_idle_timeout = 1s;
    s.state();
    const auto start = s.prepare_search();
    CHECK(start.input().wake_at == 3s);
    CHECK(start.input().waiting.at("R6") == Reason::IdleTimer);
    for (int i = 0; i < 2; ++i) {
        s.advance(400ms);
        s.state();
        CHECK(s.reserve().empty());
    }
    s.advance(200ms);
    s.state();
    auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    const auto& job = jobs.front();
    REQUIRE(job.service);
    CHECK(job.service->kind == ServiceKind::Parking);
    CHECK(mission_json(job).at("source") == "SYSTEM");
    CHECK(mission_json(job).at("kind") == "PARKING");
    CHECK(mission_json(job).at("relatedMissionId").is_null());
    CHECK(job.requested_robot_id == "R6");
    CHECK(job.service->approach == "C");
    CHECK(job.steps.front().node_id == "place");
    CHECK(job.steps.front().actions.empty());
    CHECK(same_request(job, mission_from_json(mission_json(job))));
    CHECK_FALSE(s.map().command_offers());
}

TEST_CASE("Reading service status never advances the parking clock or applies a stale queue") {
    Scenario s;
    s.settings.auto_parking = true;
    s.settings.parking_idle_timeout = 60s;
    s.state();
    REQUIRE(s.reserve().empty());
    const auto before = s.map().input_revision();
    const auto board = s.schedule.status(s.map(), s.catalog, s.context.clock);
    REQUIRE(board.waiting_current);
    CHECK(board.waiting.at("R6").reason == Reason::IdleTimer);
    CHECK(board.policy.idle_timeout == 60s);
    CHECK(s.map().input_revision() == before);
    s.add_work();
    CHECK_FALSE(s.schedule.status(s.map(), s.catalog, s.context.clock).waiting_current);
}

TEST_CASE("Replacing a registration cannot transfer an unconfirmed service claim") {
    Scenario s;
    std::string registration = "first";
    s.schedule = service::ServiceSchedule{[&](const std::string&) { return registration; }};
    s.settings.auto_parking = true;
    s.state();
    const auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    CHECK(jobs.front().trace.registration == "first");
    registration = "second";
    const auto board = s.schedule.status(s.map(), s.catalog, s.context.clock);
    CHECK_FALSE(board.reconciled);
    CHECK(board.places.empty());
    CHECK(s.schedule.has_claims());
    CHECK_FALSE(s.gate()(jobs.front()));
}

TEST_CASE("A broken observation stream restarts the parking timer") {
    Scenario s;
    s.settings.auto_parking = true;
    s.settings.parking_idle_timeout = 1s;
    s.state();
    CHECK(s.reserve().empty());
    s.advance(2s);
    s.state();
    CHECK(s.prepare_search().input().wake_at == 5s);
}

TEST_CASE("Parking needs a free explicitly permitted destination and a usable exit") {
    auto graph = site(Kind::Parking);
    SECTION("a waiting position is not parking") { graph.stations.front().kind = Kind::Waiting; }
    SECTION("no way back") { graph.edges.pop_back(); }
    SECTION("another robot occupies a second approach") { graph = site(Kind::Parking, true); }
    SECTION("restricted by station rule") { graph.stations.front().id = "restricted"; }
    Scenario s{graph};
    s.settings.auto_parking = true;
    s.rules["restricted"].station.allowed_robot_ids = std::vector<std::string>{"R7"};
    s.state();
    if (graph.stations.front().approaches.size() == 2) s.state("R7", "E");
    CHECK(s.reserve().empty());
}

TEST_CASE("A free parking approach cannot strand a robot behind an occupied exit") {
    auto graph = site(Kind::Parking);
    graph.edges.back().to = "X";
    graph.nodes.push_back({"X", {12., 0.}});
    Scenario s{graph};
    s.settings.auto_parking = true;
    s.state();
    s.state("R7", "X");
    auto search = s.prepare_search();
    const auto selection = search.run(policy, frozen).value();
    CHECK(selection.proposals.empty());
    CHECK(selection.waiting.at("R6") == Reason::WaitingForSpace);
}

TEST_CASE("A parked robot stays put and can take work without an extra service order") {
    Scenario s;
    s.settings.auto_parking = true;
    s.state("R6", "C");
    CHECK(s.prepare_search().input().waiting.at("R6") == Reason::AlreadyParked);
    s.add_work();
    CHECK(s.prepare_search().input().waiting.at("R6") == Reason::Work);
    CHECK(s.reserve().empty());
}

TEST_CASE("One physical charging station with two approaches goes to the lower battery") {
    Scenario s{site(Kind::Charging, true)};
    s.settings.auto_charging = true;
    s.state("R6", "A", 25.);
    s.state("R7", "D", 10.);
    auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    const auto& job = jobs.front();
    CHECK(job.requested_robot_id == "R7");
    const auto board = s.schedule.status(s.map(), s.catalog, s.context.clock);
    REQUIRE(board.places.size() == 1);
    CHECK(board.places.at("place").state == service::PlaceState::Reserved);
    CHECK(board.places.at("place").job.id == job.id);
    REQUIRE(board.waiting_current);
    CHECK(board.waiting.at("R6").reason == Reason::WaitingForSpace);
    CHECK(board.waiting.at("R6").type == Type::Charging);
    CHECK_FALSE(board.waiting.contains("R7"));
    CHECK(mission_json(job).at("service").at("type") == "CHARGING");
    const auto events = mission_trace::history(nullptr, job, "accepted");
    REQUIRE_FALSE(events.empty());
    CHECK(events.front().details.at("serviceType") == "CHARGING");
    CHECK(events.front().details.at("stationId") == "place");
    REQUIRE(job.service);
    CHECK(job.service->kind == ServiceKind::Charging);
    CHECK(mission_json(job).at("kind") == "CHARGING");
    CHECK(mission_json(job).at("serviceReasonCode") == "LOW_BATTERY");
    CHECK(job.service->approach == "E");
    CHECK(job.steps.front().actions.front().at("actionType") == "startCharging");
    REQUIRE(s.catalog.accept(job));
    CHECK(s.reserve().empty());
    CHECK(assignment::project(s.map().environment(), {}, s.catalog).queue.missions.empty());
    auto projected = assignment::project(s.map().environment(), {}, s.catalog, s.gate());
    REQUIRE(projected.queue.missions.size() == 1);
    const auto& request = projected.queue.missions.front();
    CHECK(request.type == Type::Charging);
    REQUIRE(request.requirements.steps.front().arrivals.size() == 1);
    CHECK(request.requirements.steps.front().arrivals.front().node_id == "E");
}

TEST_CASE("No substitute for a missing battery reading, missing threshold or unsupported charging action") {
    Scenario s{site(Kind::Charging)};
    s.settings.auto_charging = true;
    SECTION("no State power") {
        s.state("R6", "A", std::nullopt);
        CHECK(s.prepare_search().input().waiting.at("R6") == Reason::MissingPower);
    }
    SECTION("no upper limit") {
        auto limits = fixture::profile().charging;
        limits.maximum_percent.reset();
        CHECK_FALSE(service::charge_due(10., limits));
    }
    SECTION("no node or instant action") {
        s.state("R6", "A", 10., false, false);
        CHECK(s.prepare_search().input().waiting.at("R6") == Reason::NoChargingAction);
    }
    SECTION("zero is a reported level") { CHECK(service::charge_due(0., fixture::profile().charging)); }
    SECTION("above the desired minimum") {
        s.state("R6", "A", 31.);
        CHECK(s.reserve().empty());
    }
}

TEST_CASE("Critical battery excludes work even when a critical delivery is queued") {
    Scenario s{site(Kind::Charging)};
    s.settings.auto_charging = true;
    s.state("R6", "A", 10.);
    s.add_work();
    const auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    CHECK(jobs.front().service->kind == ServiceKind::Charging);
    CHECK(s.gate()(jobs.front()));
}

TEST_CASE("Matching work cancels the idle timer but work addressed elsewhere does not") {
    Scenario s;
    s.state();
    s.settings.auto_parking = true;
    SECTION("automatic work") {
        s.add_work();
        CHECK(s.prepare_search().input().waiting.at("R6") == Reason::Work);
        CHECK(s.reserve().empty());
    }
    SECTION("addressed elsewhere") {
        auto job = mission_fixture::request();
        job.requested_robot_id = "R7";
        REQUIRE(s.catalog.accept(job));
        CHECK(s.reserve().size() == 1);
    }
}

TEST_CASE("A service selection cannot be applied after its inputs change or twice") {
    Scenario s;
    s.settings.auto_parking = true;
    s.state();
    auto search = s.prepare_search();
    const auto result = search.run(policy, frozen).value();
    REQUIRE(result.proposals.size() == 1);
    SECTION("new work") { s.add_work(); }
    SECTION("battery changed while computing") {
        s.advance(1ms);
        s.state("R6", "A", 9.);
    }
    SECTION("changed settings") { s.settings.auto_parking = false; s.configure(); }
    SECTION("lost freshness") { s.advance(501ms); }
    SECTION("another review") { s.assess(); }
    SECTION("already reserved") {
        REQUIRE(s.schedule.reserve(s.map(), s.catalog, search, result, s.context.clock).value().size() == 1);
    }
    fails_with(s.schedule.reserve(s.map(), s.catalog, search, result, s.context.clock), MapFailure::OutdatedResult);
}

TEST_CASE("Uncertain database creation holds a place and confirmed refusal allows a retry") {
    Scenario s;
    s.settings.auto_parking = true;
    s.state();
    auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    CHECK(s.reserve().empty());
    s.schedule.creation_failed(jobs.front());
    CHECK(s.reserve().size() == 1);
}

TEST_CASE("A different command or an old refusal cannot cancel a newer parking request") {
    Scenario s;
    s.settings.auto_parking = true;
    s.state();
    auto first = s.reserve();
    REQUIRE(first.size() == 1);
    s.schedule.creation_failed(first.front());
    auto second = s.reserve();
    REQUIRE(second.size() == 1);
    REQUIRE(first.front().id != second.front().id);
    s.schedule.creation_failed(first.front());
    CHECK(s.reserve().empty());
    auto edited = second.front();
    edited.service->approach = "B";
    CHECK_FALSE(s.gate()(edited));
    CHECK(s.gate()(second.front()));
}

TEST_CASE("A restored service document blocks automatic replacement until recovery") {
    Scenario s;
    s.settings.auto_parking = true;
    s.state();
    auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    REQUIRE(s.catalog.accept(mission_from_json(mission_json(jobs.front()))));
    service::ServiceSchedule restarted;
    restarted.configure(s.settings, 1);
    fails_with(restarted.prepare(s.map(), s.context, {}, s.catalog), MapFailure::RecoveryRequired);
    s.map().require_inventory(true);
    REQUIRE_FALSE(restarted.restore(s.map(), s.context, s.catalog));
    CHECK_FALSE(restarted.status(s.map(), s.catalog, s.context.clock).reconciled);
    s.map().require_inventory(false);
    s.assess();
    REQUIRE(restarted.restore(s.map(), s.context, s.catalog).value());
    CHECK_FALSE(restarted.restore(s.map(), s.context, s.catalog).value());
    auto restored = restarted.prepare(s.map(), s.context, {}, s.catalog).value();
    CHECK(restored.input().claims.contains("R6"));
    CHECK(restored.run(policy, frozen).value().proposals.empty());
}

TEST_CASE("Work can displace an unissued parking trip without changing a handed-off command") {
    Scenario s;
    auto& job = s.bind_parking();
    REQUIRE(job.state == "ASSIGNED");
    REQUIRE(s.map().binding("R6")->mission.type == Type::Parking);
    s.assess(dispatch::Mode::Prepare);
    auto offers = s.map().command_offers();
    REQUIRE(offers);
    REQUIRE(offers->commands.contains("R6"));
    SECTION("work before install") {
        s.add_work();
        CHECK_FALSE(s.gate()(job));
        CHECK(s.schedule.withdraw(s.map(), job, s.context.clock));
        CHECK(job.state == "CANCELED");
        CHECK_FALSE(s.map().binding("R6"));
    }
    SECTION("flag disabled between journal and handoff") {
        const std::array selected{dispatch::Selection{"R6", "p6"}};
        auto tickets = s.map().install_commands(*offers, selected, 2s).value();
        s.settings.auto_parking = false;
        s.configure();
        CHECK_FALSE(s.map().take_command(tickets.front(), 2s));
        CHECK_FALSE(s.schedule.withdraw(s.map(), job, s.context.clock));
    }
    SECTION("work after handoff") {
        const std::array selected{dispatch::Selection{"R6", "p6"}};
        auto tickets = s.map().install_commands(*offers, selected, 2s).value();
        s.map().take_command(tickets.front(), 2s).value();
        s.add_work();
        CHECK_FALSE(s.schedule.withdraw(s.map(), job, s.context.clock));
        CHECK(s.map().binding("R6")->mission.mission_id == job.id);
    }
}

TEST_CASE("ClearPath requires a real blocked movement and does not use the parking timer") {
    Scenario s{site(Kind::Waiting)};
    place(s.map(), "R1", "A");
    s.map().set_queue({{request("delivery", "B", "R1")}, {}});
    bind_selected(s.map());
    s.state("R6", "B");
    CHECK(s.reserve().empty());
    s.settings.clear_path = true;
    auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    CHECK(jobs.front().requested_robot_id == "R6");
    CHECK(jobs.front().service->kind == ServiceKind::ClearPath);
    CHECK(jobs.front().service->waiting_for == "delivery");
    CHECK(mission_json(jobs.front()).at("kind") == "CLEAR_PATH");
    CHECK(mission_json(jobs.front()).at("relatedMissionId") == "delivery");
    CHECK(s.gate()(jobs.front()));
    s.settings.clear_path = false;
    s.configure();
    CHECK_FALSE(s.gate()(jobs.front()));
}

TEST_CASE("Turning off ClearPath does not bypass the independent parking timeout") {
    Scenario s;
    place(s.map(), "R1", "A");
    s.map().set_queue({{request("delivery", "B", "R1")}, {}});
    bind_selected(s.map());
    s.state("R6", "B");
    s.settings.auto_parking = true;
    s.settings.parking_idle_timeout = 60s;
    const auto search = s.prepare_search();
    CHECK(search.input().wake_at == 62s);
    CHECK(search.input().needs.empty());
    s.settings.clear_path = true;
    const auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    CHECK(jobs.front().service->kind == ServiceKind::ClearPath);
}

TEST_CASE("ClearPath alone never parks a robot that is not blocking a passage") {
    Scenario s;
    s.settings.clear_path = true;
    s.state();
    CHECK(s.reserve().empty());
}

TEST_CASE("Stop charging requires an observed charging process at the destination and is issued once") {
    Scenario s{site(Kind::Charging)};
    s.settings.auto_charging = true;
    s.state("R6", "A", 20.);
    auto jobs = s.reserve();
    REQUIRE(jobs.size() == 1);
    REQUIRE(s.catalog.accept(jobs.front()));
    const auto check = [&](double charge, bool charging) {
        s.advance(100ms);
        s.state("R6", "C", charge, charging);
        s.assess();
        return s.schedule.reconcile(s.map(), s.catalog, s.context.clock);
    };
    CHECK(check(90., true).empty()); // Чужая зарядка при заявке в очереди.
    auto& order = *s.catalog.find(jobs.front().id);
    REQUIRE(mission_lifecycle::assign(order, "R6", 21100));
    order.state = "COMPLETED";
    order.step_states.front().state = "COMPLETED";
    order.finished_at_ms = 21100;
    s.catalog.publish(order, 21100, {}, 1);
    CHECK(check(20., false).empty()); // Ответ о завершении действия получен раньше начала зарядки.
    CHECK(check(50., true).empty());
    const auto signals = check(90., true);
    REQUIRE(signals.size() == 1);
    CHECK(signals.front().mission == jobs.front().id);
    s.schedule.stop_result(signals.front(), service::StopOutcome::Sent);
    const auto charging = s.schedule.status(s.map(), s.catalog, s.context.clock);
    REQUIRE(charging.places.contains("place"));
    CHECK(charging.places.at("place").charging_observed);
    CHECK(charging.places.at("place").stop == service::StopOutcome::Sent);
    CHECK(check(92., true).empty());
    CHECK(check(92., false).empty());
    const auto occupied = s.schedule.status(s.map(), s.catalog, s.context.clock);
    REQUIRE(occupied.places.size() == 1);
    CHECK(occupied.places.at("place").state == service::PlaceState::Occupied);
    CHECK(occupied.places.at("place").job.id == jobs.front().id);
    CHECK(occupied.places.at("place").job.state == "COMPLETED");
    CHECK(s.prepare_search().input().frame.occupied.size() == 1);
    s.advance(100ms);
    s.state("R6", "B", 92.);
    s.assess();
    CHECK(s.schedule.reconcile(s.map(), s.catalog, s.context.clock).empty());
    const auto after = s.prepare_search();
    CHECK(after.input().claims.empty());
    CHECK(after.input().frame.occupied.empty());
    CHECK(s.schedule.status(s.map(), s.catalog, s.context.clock).places.empty());
}

} // namespace
} // namespace fleet_control::planning::service_test
