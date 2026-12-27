#include "missions/ExtensionCommand.hpp"
#include "missions/following/FollowingReview.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/ParkingExit.hpp"
#include "traffic/TrafficPassages.hpp"
#include "unit_tests/FollowingScene.hpp"

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using Action = FollowingReview::Action;
using Tick = FollowingReview::Tick;
using json = nlohmann::json;

const json& archive() {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/crossing_extension.json";
    static const auto data = json::parse(std::ifstream(file));
    return data;
}

// Три независимых входа одного прохода. State, прогресс и резерв
// не подменяем данными из более позднего подтверждения.
struct Crossing : following_test::Scene {
    ProtectedRoute wanted = archive().at("wanted").get<ProtectedRoute>();
    routing::Route via;
    std::vector<ReadyPassage> peers;
    DetourObservation motion;
    Tick tick;
    std::string leader;
    bool safe{};
    bool available{};
    Time spent{};

    explicit Crossing(const json& row) : tick(std::chrono::milliseconds(row.at("at").get<Time>())) {
        graph = replay::read_map(archive().at("graph"));
        const auto& route = archive().at("via");
        route.at("nodes").get_to(via.nodes);
        route.at("edges").get_to(via.edges);
        route.at("seconds").get_to(via.seconds);
        row.at("held").get_to(held);
        row.at("occupants").get_to(fleet);
        available = row.at("window").get<std::size_t>() > 0;
        spent = row.at("wait_ms").get<Time>();
        safe = stop_available(row.at("claims"));
        peers.push_back({row.at("opposing").get<ProtectedRoute>(), {}});
        leader = row.at("observations").begin().key();
        const auto& base = owner();
        motion = replay::read_motion(row, base);
        row.at("at").get_to(now);
        const auto& state = row.at("state");
        const auto& progress = row.at("move");
        const auto pos = std::ranges::find(fleet, leader, &TrafficOccupant::robot);
        REQUIRE(pos != fleet.end());
        REQUIRE(pos->pose);
        const auto& pose = *pos->pose;
        observe(base, base, state.at("driving").get<bool>());
        auto& robot = robots.at(leader);
        robot.mutable_pose()->set_x(pose.x);
        robot.mutable_pose()->set_y(pose.y);
        robot.set_last_node_id(state.at("node").get<std::string>());
        robot.set_paused(state.at("paused").get<bool>());
        robot.mutable_observed_order()->set_node_sequence(state.at("sequence").get<unsigned>());
        robot.mutable_observed_order()->set_update_id(state.at("update").get<unsigned>());
        robot.mutable_observed_order()->set_order_id(state.at("order").get<std::string>());
        *robot.mutable_last_state_at() = google::protobuf::util::TimeUtil::MillisecondsToTimestamp(
            now - row.at("age").get<Time>());
        auto& move = moves.at(leader);
        move.set_last_node_index(progress.at("index").get<unsigned>());
        move.set_last_node_id(progress.at("node").get<std::string>());
        move.set_total_nodes(row.at("total").get<unsigned>());
        move.set_released_nodes(progress.at("released").get<unsigned>());
        move.set_revision(progress.at("revision").get<unsigned>());
        move.set_confirmed_revision(progress.at("confirmed").get<unsigned>());
        move.set_waiting_for_release(progress.at("waiting").get<bool>());
        move.set_base_requested(progress.at("base_request").get<bool>());
    }
    ProtectedRoute& owner() {
        auto it = std::ranges::find(held, leader, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return *it;
    }

    // В сбойном кадре старый код до проверки остановки не дошёл.
    // Восстанавливаем заявки из order, полученных до этого прохода.
    bool stop_available(const json& claims) const {
        const auto stop = wanted.nodes.at(wanted.reached);
        const TimedDetourPlanner planner{graph, 1.};
        if (planner.grant_window.is_junction(stop)) return false;
        std::map<std::string, std::array<std::vector<std::string>, 1>> routes;
        TrafficPassages passages;
        std::vector<std::uint32_t> parked;
        std::vector<ParkingContinuation> exits;
        for (const auto& base : held) {
            auto& route = routes[base.robot];
            claims.at(base.robot).get_to(route[0]);
            REQUIRE(route[0].size() >= base.nodes.size());
            for (std::size_t i = 0; i < base.nodes.size(); ++i)
                REQUIRE(route[0][i] == graph.nodes.at(base.nodes[i]).id);
            passages.add_active_step(base.map, base.robot, route, {0, base.reached, base.nodes.size(), true});
            if (base.robot == wanted.robot) continue;
            if (base.terminal_parking) parked.push_back(base.nodes.back());
            const auto goal = graph.find_node(route[0].back());
            REQUIRE(goal);
            if (*goal != base.nodes.back()) exits.push_back({base.nodes.back(), *goal});
        }
        routing::Router router(graph, 1.);
        return passages.can_wait(wanted.map, graph.nodes.at(stop).id, wanted.robot) &&
            parking_exit_available(router, {stop, wanted.nodes.back()}, parked) &&
            !parking_blocks_exit(router, stop, parked, exits);
    }

    std::vector<FollowingQueue::Link> sending_command(const ExtensionCommand& command) {
        const auto read = [&](const TrafficOccupant& robot, const ProtectedRoute*) {
            const auto& state = robots.at(robot.robot);
            FollowingQueue::Peer peer{&state};
            peer.step.emplace(TrafficChanges::Step{instance, robot.robot, state.mission_id(), 0, 1,
                                                  moves.at(robot.robot), true});
            peer.extension = &command;
            return peer;
        };
        return FollowingQueue{graph, fleet, held, instance, now, read}.inspect(wanted);
    }
    FollowingReview::Choice choose(FollowingReview& review, const ExtensionCommand* command = nullptr) {
        const auto links = command ? sending_command(*command) : inspect(wanted);
        REQUIRE(links.size() == 1);
        const TimedDetourPlanner planner{graph, 1.};
        const DetourTiming timing{planner, [&](const auto&) { return motion; }, tick};
        const RouteRequest request{graph, fleet, held, wanted, via};
        auto check = request.before_turn(links.front(), timing, peers);
        if (!peers.empty() && !check.passage) return {};
        const auto end = tick + std::chrono::milliseconds(DetourTiming::max_exit_wait - spent);
        const auto deadline = std::min(end, review.deadline(wanted).value_or(end));
        return review.choose({graph, planner.grant_window, wanted, via, links, tick,
                              deadline, safe, false, 0, available, check});
    }
};
}

TEST_CASE("Crossing extension must not send a waiting robot back between order and State",
          "[route-request][crossing-extension]") {
    for (auto run : {"next1", "next7", "next8", "next3", "pause1"}) {
        const auto& trip = archive().at(run);
        CAPTURE(run);
        FollowingReview review;
        Crossing start(trip[0]);
        const auto first = start.choose(review);
        REQUIRE(first.action == Action::Wait);
        REQUIRE(first.until == start.tick + 10s);
        for (std::size_t i = 1; i < trip.size(); ++i) {
            const auto& row = trip[i];
            CAPTURE(row.at("line"));
            Crossing current(row);
            REQUIRE(current.safe);
            REQUIRE(current.available);
            const auto before = current.held;
            const auto result = current.choose(review);
            const auto& state = row.at("state");
            if (state.at("paused").get<bool>()) {
                CHECK(result.action == Action::NotApplicable);
            } else if (row.at("move").at("revision") != state.at("update") || !state.at("driving").get<bool>()) {
                CHECK(result.action == Action::Sync);
                CHECK(result.until == std::min(first.until, current.tick + 1s));
            } else {
                CHECK(result.action == Action::Wait);
                CHECK(result.until == first.until);
            }
            CHECK(result.edges == 0);
            CHECK(current.held == before);
        }
    }
}

TEST_CASE("Only the existing wait on the same passage can survive a new revision",
          "[route-request][crossing-extension]") {
    const auto& trip = archive().at("next1");
    Crossing start(trip[0]), prior(trip[1]), pending(trip[2]);
    FollowingReview review;
    const auto first = start.choose(review);
    REQUIRE(first.action == Action::Wait);
    REQUIRE(prior.choose(review).action == Action::Wait);
    auto& robot = pending.robots.at(pending.leader);
    auto& move = pending.moves.at(pending.leader);
    const auto& old = prior.moves.at(prior.leader);

    SECTION("No wait starts on an unconfirmed extension") {
        FollowingReview none;
        CHECK(pending.choose(none).action == Action::NotApplicable);
        CHECK_FALSE(none.deadline(pending.wanted));
        return;
    }
    SECTION("The same incoming edge stays with the ordinary following rule") {
        auto& base = pending.owner();
        const auto& path = pending.wanted;
        base.nodes.at(base.reached - 1) = path.nodes.at(path.reached);
        base.edges.at(base.reached - 1) = path.edges.at(path.reached);
        const auto links = pending.inspect(path);
        REQUIRE(links.size() == 1);
        REQUIRE(links[0].extending);
        const TimedDetourPlanner planner{pending.graph, 1.};
        const DetourTiming timing{planner, [&](const auto&) { return pending.motion; }, pending.tick};
        const RouteRequest request{pending.graph, pending.fleet, pending.held, path, pending.via};
        CHECK(request.before_turn(links[0], timing, {}).reason == RouteRequest::Reason::None);
        return;
    }
    SECTION("A duplicate update cannot restart either deadline") {
        const auto sync = pending.choose(review);
        REQUIRE(sync.action == Action::Sync);
        CHECK(sync.until == pending.tick + 1s);
        pending.tick += 999ms;
        CHECK(pending.choose(review).until == sync.until);
        pending.tick += 1ms;
        CHECK(pending.choose(review).action == Action::Expired);
        pending.tick += 1ms;
        CHECK(pending.choose(review).action == Action::Expired);
        return;
    }
    SECTION("The original deadline can expire during the state check") {
        pending.tick = first.until - 13ms;
        const auto choice = pending.choose(review);
        REQUIRE(choice.action == Action::Sync);
        CHECK(choice.until == first.until);
        pending.tick = first.until;
        CHECK(pending.choose(review).action == Action::Expired);
        return;
    }
    SECTION("Both orders of delivery keep the reserved exit and do not authorize any edge") {
        ExtensionCommand command(ExtensionCommand::prepare(robot.mission_id(), 0, old, move.released_nodes()), old);
        SECTION("State before progress") {
            move = old;
            robot.mutable_observed_order()->set_update_id(command.request().revision());
        }
        SECTION("Dispatch has not replied") { move = old; }
        SECTION("Progress before State") { command.observe(move); }
        SECTION("Confirmed progress before State, command already retired") {
            move.set_confirmed_revision(move.revision());
            CHECK(pending.choose(review).action == Action::Sync);
            return;
        }
        const auto choice = pending.choose(review, &command);
        CHECK(choice.action == Action::Sync);
        CHECK(choice.edges == 0);
        CHECK(review.deadline(pending.wanted) == first.until);
        return;
    }
    SECTION("After confirmation the next reservation cannot push the original limit back") {
        REQUIRE(pending.choose(review).action == Action::Sync);
        Crossing accepted(archive().at("next8")[2]);
        accepted.tick = pending.tick + 100ms;
        auto& peer = accepted.held.back();
        REQUIRE(peer.robot == accepted.peers.front().path.robot);
        peer = accepted.peers.front().path;
        peer.nodes.resize(3);
        peer.edges.resize(2);
        FollowingReview fresh;
        CHECK(accepted.choose(fresh).action == Action::NotApplicable);
        const auto choice = accepted.choose(review);
        CHECK(choice.action == Action::Wait);
        CHECK(choice.until == first.until);
        CHECK(choice.edges == 0);
        return;
    }
    SECTION("A scoped or failed command cannot maintain the wait") {
        ExtensionCommand command(ExtensionCommand::prepare(robot.mission_id(), 0, old, move.released_nodes()), old);
        SECTION("Scoped") { command.require_scope(); }
        SECTION("Blocked") { command.block("cancelled"); }
        CHECK(pending.choose(review, &command).action == Action::NotApplicable);
        return;
    }
    SECTION("Pause") { robot.set_paused(true); }
    SECTION("Safety stop") { robot.mutable_safety()->set_field_violation(true); }
    SECTION("Stopped between nodes") { robot.set_driving(false); }
    SECTION("Unsafe stop") { pending.safe = false; }
    SECTION("No pose") { robot.clear_pose(); }
    SECTION("Stale state") { pending.now += 120000; }
    SECTION("Another mission") { pending.owner().key += "-new"; }
    SECTION("Another step") { ++pending.steps[pending.leader]; }
    SECTION("Another order") { robot.mutable_observed_order()->set_order_id("different-s0"); }
    SECTION("Another exit") { pending.owner().edges[2] = 0; }
    SECTION("Changed sequence") { robot.mutable_observed_order()->set_node_sequence(2); }
    SECTION("Retry without a known command") { pending.sending.insert(pending.leader); }
    SECTION("No additional node") {
        pending.owner().nodes.pop_back();
        pending.owner().edges.pop_back();
        move.set_released_nodes(old.released_nodes());
    }
    SECTION("Revisions are not adjacent") { move.set_revision(old.revision() + 2); }
    SECTION("Rejected update") { move.set_update_rejected("blocked"); }
    SECTION("Another robot needs this stop") {
        auto& path = pending.peers.front().path;
        path.nodes.back() = pending.wanted.nodes[pending.wanted.reached];
    }
    CHECK(pending.choose(review).action == Action::NotApplicable);
}
