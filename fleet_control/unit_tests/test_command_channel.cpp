#include "DispatchFixture.hpp"
#include "fleet/CommandChannel.hpp"

#include <deque>
#include <utility>
#include <vector>

namespace fleet_control::planning::assignment_test {
namespace {

using namespace dispatch_fixture;
using dispatch::Attention;
using dispatch::Handling;
using dispatch::Reply;
using dispatch::Storage;
namespace db = fms::database::v1;

template<class Input, class Output>
struct Call {
    Input request;
    Reply<Output> finish;
};

struct Exchange {
    using Row = db::ControlCommandRecord;
    snapshots::Milliseconds now{2s};
    dispatch::Admission permit{"dispatch-1", 0, 1};
    dispatch::Destination target{"floor", 7, "R6", "M"};
    std::deque<Call<Row, Storage>> writes;
    std::deque<Call<Row, bool>> discards;
    std::deque<Call<dispatch::Request, dispatch::MotionResponse>> sends;
    std::deque<Call<wire::GetMissionRequest, dispatch::Observation>> reads;
    std::deque<Call<wire::CancelMissionRequest, bool>> stops;
    std::vector<std::optional<wire::MotionScope>> scopes;
    std::vector<dispatch::DeliveryEvent> events;
    MapPlanningContext& map;
    dispatch::CommandChannel channel;

    explicit Exchange(MapPlanningContext& owner) : map(owner), channel(
        {
            [this](runtime::Update action) { action(map); return true; },
            [this] { return now; },
            [this](const dispatch::Destination&) { return permit; },
            [this](dispatch::DeliveryEvent result) { events.push_back(std::move(result)); }
        },
        {
            [](dispatch::Offers offer, std::uint32_t attempt, Reply<dispatch::Preparation> done) {
                wire::AddMissionRequest request;
                request.set_attempt(attempt);
                done(dispatch::PreparedRequest::start(offer, offer.commands.begin()->first, std::move(request)));
            },
            [this](Row row, Reply<Storage> done) { writes.push_back({std::move(row), std::move(done)}); },
            [this](Row row, Reply<bool> done) { discards.push_back({std::move(row), std::move(done)}); },
            [this](dispatch::Request request, std::optional<wire::MotionScope> scope,
                   Reply<dispatch::MotionResponse> done) {
                scopes.push_back(std::move(scope));
                sends.push_back({std::move(request), std::move(done)});
            },
            [this](wire::GetMissionRequest request, Reply<dispatch::Observation> done) {
                reads.push_back({std::move(request), std::move(done)});
            },
            [this](wire::CancelMissionRequest request, Reply<bool> done) {
                stops.push_back({std::move(request), std::move(done)});
            }
        }) {}

    void plan(std::size_t count = 1) {
        const auto offers = calculate(map);
        auto commands = channel.commands();
        const auto selected = commands.select(*offers);
        REQUIRE(selected.size() == count);
        commands.complete(map.install_commands(*offers, selected, now));
    }

    template<class T>
    bool last(T expected) const {
        return !events.empty() && std::holds_alternative<T>(events.back().result) &&
               std::get<T>(events.back().result) == expected;
    }

    void state(snapshots::LiveState sample) {
        now = 2010ms;
        robot_state(map, std::move(sample));
        channel.state_received(map, "R6");
    }

    void cancel() {
        permit.cancelling = true;
        channel.cancel(target, permit.add_attempt);
    }
};

TEST_CASE("Only a committed private command permits a single transmission") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    Exchange io{to_c(registry)};
    io.permit.add_attempt = 3;
    io.plan();
    REQUIRE(io.writes.size() == 1);
    CHECK(io.sends.empty());
    const auto& row = io.writes.front().request;
    CHECK(row.command_id().starts_with("planning/2/"));
    CHECK(row.attempt() == 3);
    CHECK(row.kind() == db::CONTROL_COMMAND_KIND_ADD_MISSION);
    io.writes.front().finish(Storage::Uncertain);
    CHECK(io.last(Attention::StorageUncertain));
    CHECK(io.sends.empty());
    io.channel.review("R6");
    REQUIRE(io.writes.size() == 2);
    CHECK(io.writes.back().request.SerializeAsString() == row.SerializeAsString());
    io.writes.front().finish(Storage::Open);
    CHECK(io.sends.empty());
    io.writes.back().finish(Storage::Open);
    io.writes.back().finish(Storage::Open);
    REQUIRE(io.sends.size() == 1);
    CHECK_FALSE(io.scopes.front());
    CHECK(std::get<wire::AddMissionRequest>(io.sends.front().request).SerializeAsString() == row.request_proto());
}

TEST_CASE("A closed journal or another owner's command cannot be sent or discarded") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    Exchange io{to_c(registry)};
    io.plan();
    io.writes.at(0).finish(Storage::Conflict);
    io.channel.review("R6");
    CHECK(io.last(Attention::JournalConflict));
    CHECK(io.writes.size() == 1);
    CHECK(io.sends.empty());
    CHECK(io.discards.empty());
    CHECK(io.map.state().reservations.robots.at("R6").route->pending);
}

TEST_CASE("Admission and map freshness are checked again after COMMIT") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    Exchange io{to_c(registry)};
    io.plan();
    SECTION("deadline") { io.now = 30s; }
    SECTION("a new State changes the robot position") {
        auto updated = io.map.observation("R6")->state;
        updated.facts.position.x = 0.05;
        io.state(std::move(updated));
    }
    SECTION("registry unavailable") { io.map.set_inputs_available(false); }
    SECTION("new permission") { ++io.permit.generation; }
    SECTION("new session") { io.permit.instance = "dispatch-2"; }
    SECTION("another Add attempt") { ++io.permit.add_attempt; }
    SECTION("cancel during Put") { io.cancel(); }
    SECTION("different admission mode") { io.permit.recovery = dispatch::RecoveryPermit{2, 1}; }
    io.writes.at(0).finish(Storage::Open);
    REQUIRE(io.discards.size() == 1);
    CHECK(io.discards.front().request.SerializeAsString() == io.writes.front().request.SerializeAsString());
    io.discards.front().finish(false);
    CHECK(io.last(Attention::DiscardUncertain));
    CHECK(io.map.state().reservations.robots.at("R6").route->pending);
    io.channel.review("R6");
    REQUIRE(io.discards.size() == 2);
    io.discards.back().finish(true);
    CHECK(io.last(Handling::CancelledBeforeSend));
    CHECK(io.sends.empty());
    CHECK(io.stops.empty());
    CHECK(io.writes.size() == 1);
    CHECK_FALSE(io.map.state().reservations.robots.at("R6").route);
}

TEST_CASE("Recovery uses an explicit scoped envelope around the original command") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    Exchange io{to_c(registry)};
    io.permit.recovery = dispatch::RecoveryPermit{17, 41};
    io.permit.add_attempt = 5;
    SECTION("scoped Add with a moving base is deferred") {
        io.plan(0);
        CHECK(io.writes.empty());
        CHECK(io.sends.empty());
    }
    SECTION("scoped extension of the existing order") {
        auto live = running(io.map);
        live.set_add_attempt(5);
        io.plan();
        io.reads.at(0).finish(live);
        io.writes.at(0).finish(Storage::Open);
        REQUIRE(io.scopes.at(0));
        const auto& scope = *io.scopes.front();
        CHECK(scope.robot_epoch() == 41);
        CHECK(scope.revision() == 17);
        CHECK(scope.robot_id() == "R6");
        CHECK(scope.instance_id() == "dispatch-1");
        CHECK(scope.add_attempt() == 5);
        io.sends.at(0).finish(std::monostate{});
        CHECK(io.sends.size() == 1);
        REQUIRE(io.reads.size() == 2);
        CHECK(io.reads.back().request.expected_add_attempt() == 5);
    }
}

TEST_CASE("Disconnect while writing a grant only permits closing the unsent record") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    Exchange io{to_c(registry)};
    io.plan();
    io.channel.suspend("R6");
    CHECK_FALSE(io.channel.journal_ready("R6"));
    io.writes.at(0).finish(Storage::Open);
    CHECK(io.sends.empty());
    io.discards.at(0).finish(true);
    CHECK(io.channel.journal_ready("R6"));
    CHECK_FALSE(io.channel.resume(io.map, {}));
}

TEST_CASE("Disconnect after transmission fences delayed callbacks") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    Exchange io{to_c(registry)};
    io.plan();
    io.writes.at(0).finish(Storage::Open);
    io.channel.suspend("R6");
    io.sends.at(0).finish(admitted());
    io.channel.status("dispatch-1", admitted().status());
    REQUIRE(io.events.size() == 2);
    CHECK(io.events.front().sent);
    REQUIRE(io.events.front().ticket);
    CHECK(io.events.front().command_id == io.events.front().ticket->command_id);
    CHECK(io.last(Handling::Unknown));
    CHECK(io.map.state().reservations.robots.at("R6").route->pending);
    CHECK(io.discards.empty());
    CHECK(io.channel.journal_ready("R6"));
}

TEST_CASE("A matching early mission status and fresh State settle a command exactly once") {
    PlanningRegistry registry{release_to_b};
    Exchange io{to_c(registry)};
    io.plan();
    io.writes.at(0).finish(Storage::Open);
    auto status = admitted().status();
    auto* progress = status.mutable_steps(0)->mutable_move();
    progress->set_last_node_id("A");
    progress->set_released_nodes(2);
    progress->set_total_nodes(3);
    io.channel.status("other", status);
    REQUIRE(io.events.size() == 1);
    CHECK(io.events.front().sent);
    REQUIRE(io.events.front().ticket);
    CHECK(io.events.front().command_id == io.events.front().ticket->command_id);
    CHECK(io.last(Handling::AwaitingDispatch));
    io.channel.status("dispatch-1", status);
    CHECK(io.last(Handling::AwaitingDispatch));
    io.sends.at(0).finish(admitted());
    CHECK(io.last(Handling::AwaitingState));
    auto state = io.map.observation("R6")->state;
    state.facts.idle = false;
    state.facts.mission_id = "M";
    state.facts.order_id = "M-s0";
    state.facts.route_pending = true;
    state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    io.state(std::move(state));
    CHECK(io.last(Handling::Accepted));
    const auto events = io.events.size();
    io.sends.front().finish(std::monostate{});
    io.channel.state_received(io.map, "R6");
    CHECK(io.events.size() == events);
    CHECK(io.reads.empty());
    CHECK_FALSE(io.map.state().reservations.robots.at("R6").route->pending);
}

TEST_CASE("A review before the first robot State cannot invalidate an acknowledged Add") {
    PlanningRegistry registry{release_to_b};
    Exchange io{to_c(registry)};
    io.plan();
    io.writes.at(0).finish(Storage::Open);
    auto status = admitted().status();
    auto* progress = status.mutable_steps(0)->mutable_move();
    progress->set_last_node_id("A");
    progress->set_released_nodes(2);
    progress->set_total_nodes(3);
    io.channel.status("dispatch-1", status);
    io.sends.at(0).finish(admitted());
    REQUIRE(io.last(Handling::AwaitingState));

    io.channel.review("R6");
    CHECK(io.reads.empty());
    CHECK(io.last(Handling::AwaitingState));
    CHECK(io.map.state().reservations.robots.at("R6").route->pending);
    auto state = io.map.observation("R6")->state;
    state.facts.idle = false;
    state.facts.mission_id = "M";
    state.facts.order_id = "M-s0";
    state.facts.route_pending = true;
    state.facts.next_edge = snapshots::ReleasedEdge{"ab", 1};
    io.state(std::move(state));
    CHECK(io.last(Handling::Accepted));
    CHECK(io.sends.size() == 1);
}

TEST_CASE("An unavailable scoped read after Add keeps the route and retries only observation") {
    PlanningRegistry registry{release_to_b};
    Exchange io{to_c(registry)};
    io.plan();
    io.writes.at(0).finish(Storage::Open);
    io.sends.at(0).finish(admitted());
    REQUIRE(io.last(Handling::AwaitingRobot));
    io.channel.review("R6");
    io.reads.at(0).finish(std::nullopt);
    CHECK(io.last(Handling::AwaitingRobot));
    io.channel.review("R6");
    CHECK(io.reads.size() == 2);
    CHECK(io.sends.size() == 1);
    CHECK(io.map.state().reservations.robots.at("R6").route->pending);
}

TEST_CASE("A lost Extend response uses a scoped read and never repeats the motion") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    Exchange io{to_c(registry)};
    auto live = running(io.map);
    io.plan();
    REQUIRE(io.reads.size() == 1);
    CHECK(io.writes.empty());
    const auto& request = io.reads.front().request;
    CHECK(request.expected_robot_id() == "R6");
    CHECK(request.expected_instance_id() == "dispatch-1");
    CHECK(request.has_expected_add_attempt());
    io.reads.front().finish(live);
    const auto& row = io.writes.at(0).request;
    CHECK(row.move_node_id() == "s0");
    CHECK(row.revision() == 8);
    io.writes.front().finish(Storage::Open);
    CHECK(std::get<wire::ExtendMissionRequest>(io.sends.at(0).request).SerializeAsString() == row.request_proto());
    io.sends.front().finish(std::monostate{});
    REQUIRE(io.reads.size() == 2);
    CHECK(io.last(Handling::Unknown));
    io.sends.front().finish(wire::ExtendMissionResponse{});
    io.reads.back().finish(std::nullopt);
    CHECK(io.last(Attention::ReconciliationRequired));
    io.channel.review("R6");
    REQUIRE(io.reads.size() == 3);
    live.mutable_mission()->mutable_nodes(0)->mutable_move()->set_released_nodes(3);
    auto* progress = live.mutable_status()->mutable_steps(0)->mutable_move();
    progress->set_revision(8);
    progress->set_confirmed_revision(8);
    progress->set_released_nodes(3);
    auto state = io.map.observation("R6")->state;
    state.facts.order_update = 4;
    io.state(std::move(state));
    SECTION("matching route") {
        io.reads.back().finish(live);
        CHECK(io.last(Handling::Accepted));
        CHECK(io.map.state().reservations.robots.at("R6").route->execution.revision == 8);
    }
    SECTION("another attempt remains protected") {
        live.set_add_attempt(1);
        io.reads.back().finish(live);
        CHECK(io.last(Attention::ReconciliationRequired));
        CHECK(io.map.state().reservations.robots.at("R6").route->pending);
    }
    CHECK(io.sends.size() == 1);
    CHECK(io.discards.empty());
}

TEST_CASE("A rejected update leaves the earlier grant in force after State") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    Exchange io{to_c(registry)};
    auto live = running(io.map);
    mark_started(*live.mutable_status());
    io.plan();
    io.reads.at(0).finish(live);
    io.writes.at(0).finish(Storage::Open);
    auto* progress = live.mutable_status()->mutable_steps(0)->mutable_move();
    progress->set_revision(8);
    progress->set_released_nodes(3);
    wire::ExtendMissionResponse ack;
    *ack.mutable_progress() = *progress;
    io.sends.at(0).finish(ack);
    progress->set_update_rejected("ORDER_UPDATE_ERROR");
    io.channel.status("dispatch-1", live.status());
    CHECK(io.last(Handling::AwaitingState));
    io.state(io.map.observation("R6")->state);
    CHECK(io.last(Handling::Rejected));
    CHECK(io.map.state().reservations.robots.at("R6").route->execution.revision == 7);
    CHECK(io.map.observation("R6")->state.facts.order_update == 3);
}

TEST_CASE("Cancel is journalled and scoped and its acknowledgement cannot release a moving robot") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    Exchange io{to_c(registry)};
    auto live = running(io.map);
    review(io.map);
    const auto before = io.map.state().reservations.robots.at("R6");
    io.cancel();
    io.cancel();
    CHECK_FALSE(io.channel.closed(io.map, {}));
    REQUIRE(io.writes.size() == 1);
    const auto& row = io.writes.front().request;
    CHECK(row.kind() == db::CONTROL_COMMAND_KIND_CANCEL_MISSION);
    CHECK(io.stops.empty());
    io.writes.front().finish(Storage::Open);
    REQUIRE(io.reads.size() == 1);
    CHECK(io.stops.empty());
    SECTION("current execution") {
        io.reads.front().finish(live);
        REQUIRE(io.stops.size() == 1);
        CHECK(io.stops.front().request.SerializeAsString() == row.request_proto());
        io.stops.front().finish(true);
        CHECK(io.last(Attention::WaitingForStop));
    }
    SECTION("unknown cancellation cannot be repeated") {
        io.reads.front().finish(live);
        io.stops.at(0).finish(false);
        io.cancel();
        io.channel.review("R6");
        CHECK(io.last(Attention::ReconciliationRequired));
        CHECK(io.stops.size() == 1);
        CHECK(io.writes.size() == 1);
    }
    SECTION("a transient failure before Cancel retries only the scoped read") {
        io.reads.front().finish(std::nullopt);
        CHECK_FALSE(io.last(Attention::ReconciliationRequired));
        CHECK(io.stops.empty());
        io.channel.review("R6");
        REQUIRE(io.reads.size() == 2);
        io.reads.back().finish(live);
        CHECK(io.stops.size() == 1);
        CHECK(io.writes.size() == 1);
    }
    SECTION("attempt changed") {
        live.set_add_attempt(2);
        io.reads.front().finish(live);
        CHECK(io.last(Attention::ReconciliationRequired));
        CHECK(io.stops.empty());
    }
    CHECK(io.map.state().reservations.robots.at("R6") == before);
    CHECK(io.discards.empty());
}

TEST_CASE("An unavailable read while preparing an extension waits for review without issuing a new grant") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    Exchange io{to_c(registry)};
    auto live = running(io.map);
    io.plan();
    io.reads.at(0).finish(std::nullopt);
    CHECK(io.events.empty());
    CHECK(io.writes.empty());
    CHECK(io.map.state().reservations.robots.at("R6").route->pending);
    io.channel.review("R6");
    io.channel.review("R6");
    REQUIRE(io.reads.size() == 2);
    SECTION("same execution") {
        io.reads.back().finish(live);
        CHECK(io.writes.size() == 1);
        CHECK(io.sends.empty());
    }
    SECTION("permission lost before the retry returned") {
        io.channel.suspend("R6");
        io.reads.back().finish(live);
        CHECK(io.writes.empty());
        CHECK(io.last(Handling::CancelledBeforeSend));
    }
}

TEST_CASE("A stale read of the previous revision cannot start a journal write") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    Exchange io{to_c(registry)};
    auto live = running(io.map);
    io.plan();
    live.set_add_attempt(3);
    io.reads.at(0).finish(live);
    CHECK(io.writes.empty());
    CHECK(io.sends.empty());
    CHECK(io.last(Handling::CancelledBeforeSend));
    CHECK(io.map.state().reservations.robots.at("R6").route->execution.revision == 7);
}

TEST_CASE("A journal reply cannot outlive the channel that made the reservation") {
    PlanningRegistry registry{traffic::BaseHorizon{3., 2.}};
    auto& map = to_c(registry);
    Reply<Storage> reply;
    {
        Exchange io{map};
        io.plan();
        reply = io.writes.at(0).finish;
    }
    reply(Storage::Open);
    CHECK(map.state().reservations.robots.at("R6").route->pending);
}

TEST_CASE("Two robots in a batch have independent delivery results") {
    PlanningRegistry registry{traffic::BaseHorizon{8., 4.}};
    auto& map = parallel(registry);
    bind_selected(map, 2);
    Exchange io{map};
    io.plan(2);
    REQUIRE(io.writes.size() == 2);
    io.writes.at(0).finish(Storage::Open);
    io.writes.at(1).finish(Storage::Open);
    REQUIRE(io.sends.size() == 2);
    io.sends.at(1).finish(std::monostate{});
    auto ack = admitted();
    ack.mutable_status()->set_mission_id("M1");
    io.sends.at(0).finish(ack);
    CHECK(io.last(Handling::AwaitingRobot));
    REQUIRE(io.reads.size() == 1);
    CHECK(io.reads.front().request.expected_robot_id() == "R7");
    CHECK(map.state().commands.at("R7").latest->feedback.receipt.outcome == traffic::CommandOutcome::Unknown);
    CHECK(map.state().reservations.robots.at("R6").route->pending);
    CHECK(map.state().reservations.robots.at("R7").route->pending);
}

} // namespace
} // namespace fleet_control::planning::assignment_test
