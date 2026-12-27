#include "missions/MoveObservation.hpp"
#include "missions/following/FollowingReview.hpp"
#include "traffic/GroupDetour.hpp"
#include "unit_tests/FollowingScene.hpp"

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using Action = FollowingReview::Action;
using Reason = RouteRequest::Reason;
using Tick = FollowingReview::Tick;
using json = nlohmann::json;

const json& saved(const std::string& line) {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/route_request.json";
    static const auto frames = json::parse(std::ifstream(file));
    return frames.at(line);
}

struct Turn : following_test::Frame {
    TimedDetourPlanner planner{graph, 1.};
    const GrantWindow& window = planner.grant_window;
    routing::Route via;
    std::vector<ReadyPassage> opposing;
    std::string id;
    DetourObservation motion;
    std::optional<DetourWait> wait;
    FollowingReview review;
    const Tick start{100s};
    Tick tick = start;
    std::optional<Tick> deadline;
    bool safe = true;

    explicit Turn(const std::string& line) : Frame("", &saved(line)) {
        const auto& row = saved(line);
        id = row.at("link").at("robot").get<std::string>();
        const auto& peer = row.at("peers").front();
        robots.at(id).mutable_observed_order()->set_idle(peer.at("state").at("idle").get<bool>());
        const auto& route = row.at("via");
        route.at("nodes").get_to(via.nodes);
        route.at("edges").get_to(via.edges);
        route.at("seconds").get_to(via.seconds);
        REQUIRE(row.at("window").get<unsigned>() > 0);
        REQUIRE(via.nodes.at(1) == wanted.nodes.at(wanted.reached - 1));
        REQUIRE_FALSE(window.is_junction(wanted.nodes.at(wanted.reached)));
        const auto& prior = row.at("prior");
        if (!prior.is_null()) {
            deadline = start + std::chrono::milliseconds(prior.at("left_ms").get<Time>());
            wait = DetourWait{prior.at("route"), prior.at("blocker"), prior.at("base"),
                              prior.at("reached"), *deadline, prior.at("reason")};
            wait->confirmed_exit = prior.at("confirmed_exit");
        }
        if (row.at("opposed").get<bool>()) {
            for (const auto& peer_path : row.at("opposing"))
                opposing.push_back({peer_path.get<ProtectedRoute>(), {}});
            REQUIRE_FALSE(opposing.empty());
        }
        motion = replay::read_motion(json{{"observations", {{id, row.at("motion")}}}}, owner());
    }

    ProtectedRoute& owner() {
        auto it = std::ranges::find(held, id, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return *it;
    }

    RouteRequest::Check check(const std::vector<FollowingQueue::Link>& links) {
        REQUIRE(links.size() == 1);
        const RouteRequest request{graph, fleet, held, wanted, via};
        const DetourTiming timing{planner, [this](const auto&) { return motion; }, tick, wait ? &*wait : nullptr};
        return request.before_turn(links.front(), timing, opposing);
    }

    FollowingReview::Choice choose(bool enabled = true) {
        auto links = queue();
        auto req = enabled ? check(links) : RouteRequest::Check{};
        if (!opposing.empty() && !req.passage) return {};
        return review.choose({graph, window, wanted, via, links, tick, deadline, safe, false, 0, true, req});
    }
};
} // namespace

TEST_CASE("B30: keep an existing request between final State and release", "[route-request][release-gap]") {
    Turn scene("6350");
    auto& robot = scene.robots.at(scene.id);
    auto& move = scene.moves.at(scene.id);
    const auto original = scene.held;
    REQUIRE(scene.wait);
    REQUIRE(scene.queue().front().final_update);
    REQUIRE_FALSE(scene.queue().front().adjacent_update);
    REQUIRE(scene.check(scene.queue()).reason == Reason::Release);
    CHECK(scene.choose(false).action == Action::OutOfSync);
    bool checked_deadline = false;
    SECTION("same tick and new State keep one sync deadline") {
        const auto first = scene.choose();
        REQUIRE(first.action == Action::Sync);
        CHECK(first.edges == 0);
        CHECK(first.until == scene.start + 1s);
        CHECK(first.peer == scene.id);
        CHECK(first.detour_ms == 67059);
        CHECK(first.direct_ms == 47019);
        scene.tick += 18ms;
        CHECK(scene.choose().until == first.until);
        scene.tick = first.until;
        CHECK(scene.choose().action == Action::Expired);
        scene.tick += 100ms;
        CHECK(scene.choose().action == Action::Expired);
        CHECK(scene.held == original);
        checked_deadline = true;
    }
    SECTION("use the earlier deadline") {
        scene.deadline = scene.wait->until = scene.start + 37ms;
        CHECK(scene.choose().until == *scene.deadline);
        scene.tick = *scene.deadline;
    }
    SECTION("ordinary idle without a prior exit") { scene.wait.reset(); }
    SECTION("no final confirmation") { scene.wait->confirmed_exit = false; }
    SECTION("another revision of the owner") { robot.mutable_observed_order()->set_update_id(2); }
    SECTION("another mission") { scene.wait->route_key += "x"; }
    SECTION("another held step") { scene.wait->blocker_key += "x"; }
    SECTION("another blocker") { scene.wait->blocker += "x"; }
    SECTION("owner has advanced") { ++scene.wait->blocker_reached; }
    SECTION("synchronization cannot override a group") { scene.wait->parallel_exit = true; }
    SECTION("occupied stop") { scene.safe = false; }
    SECTION("new stream") { scene.instance = "other"; }
    SECTION("pending command") { scene.sending.insert(scene.id); }
    SECTION("wrong last node index") { move.set_last_node_index(0); }
    SECTION("old command") { move.set_confirmed_revision(0); }
    SECTION("old State") { scene.now += DetourTiming::state_interval + 1; }
    SECTION("pause") { robot.set_paused(true); }
    SECTION("stop on safety field") { robot.mutable_safety()->set_field_violation(true); }
    SECTION("intermediate stop") { move.set_total_nodes(move.total_nodes()+1); }
    SECTION("wrong order") { robot.mutable_observed_order()->set_order_id("unrelated-s0"); }
    SECTION("wrong sequence") { robot.mutable_observed_order()->set_node_sequence(10); }
    SECTION("wrong map") { robot.mutable_pose()->set_map_id("another"); }
    if (!checked_deadline) {
        const auto state = scene.queue().front().state;
        const auto expected = scene.safe && state == FollowingQueue::State::OutOfSync
            ? Action::OutOfSync : Action::NotApplicable;
        const auto result = scene.choose();
        CHECK(result.action == expected);
        CHECK(result.until == Tick{});
        CHECK(result.edges == 0);
    }
}

TEST_CASE("B30: compare an immediate reversal with an accepted crossing", "[route-request][crossing-turn]") {
    Turn scene("4978");
    const auto original = scene.held;
    REQUIRE(scene.opposing.size() == 1);
    REQUIRE(scene.check(scene.queue()).reason == Reason::Crossing);
    CHECK(scene.choose(false).action == Action::NotApplicable);
    bool checked_deadline = false;
    SECTION("the opposing request uses the same exit as the owner") {
        const auto result = scene.choose();
        REQUIRE(result.action == Action::Wait);
        CHECK(result.peer == scene.id);
        CHECK(result.direct_ms == 31876);
        CHECK(result.detour_ms == 81948);
        CHECK(result.edges == 0);
        CHECK(result.until == scene.start + 10s);
        scene.tick += 7s;
        CHECK(scene.choose().until == result.until);
        scene.tick = result.until;
        CHECK(scene.choose().action == Action::Expired);
        CHECK(scene.held == original);
        checked_deadline = true;
    }
    SECTION("peer needs this stop") { scene.opposing.front().path.nodes.back() = scene.wanted.nodes[scene.wanted.reached]; }
    SECTION("peer turns across the exit") { scene.opposing.front().path.nodes[7] = scene.wanted.nodes.back(); }
    SECTION("same exit only on a second lap") {
        auto& path = scene.opposing.front().path;
        path.nodes.at(path.reached + 1) = scene.wanted.nodes.at(scene.wanted.reached + 1);
    }
    SECTION("a second opposing request needs our stop") {
        auto peer = scene.opposing.front();
        peer.path.robot = "another";
        peer.path.nodes.back() = scene.wanted.nodes.at(scene.wanted.reached);
        scene.opposing.push_back(peer);
    }
    SECTION("a parked robot blocks the continuation after the crossing") {
        scene.fleet.push_back({"parked",scene.wanted.map,scene.graph.nodes.at(scene.wanted.nodes.back()).id,true});
    }
    SECTION("stop not admitted") { scene.safe = false; }
    SECTION("exit not confirmed") { scene.motion.confirmed_exit_edges = 1; }
    SECTION("different order") { ++scene.motion.moving_order->revision; }
    SECTION("no accepted order") { scene.motion.moving_order.reset(); }
    SECTION("not enough time for the exit") { scene.deadline = scene.start + 4s; }
    SECTION("paused leader") { scene.robots.at(scene.id).set_paused(true); }
    SECTION("lost confirmation") { scene.robots.at(scene.id).set_driving(false); }
    SECTION("a new plan has a different start") { scene.via.nodes[1] = scene.wanted.nodes.back(); }
    if (!checked_deadline) CHECK(scene.choose().action == Action::NotApplicable);
}

TEST_CASE("B30: preserve a cheaper detour from a blocked branch", "[route-request][crossing-turn]") {
    Turn scene("5828");
    const auto result = scene.choose();
    CHECK(result.direct_ms == 58899);
    CHECK(result.detour_ms == 52525);
    CHECK(result.action == Action::Detour);
    CHECK_FALSE(scene.review.deadline(scene.wanted));
}

namespace {
// Контрфактическая проверка. Только робот, которому предлагали разворот,
// остаётся на месте. Состояние всех остальных берём из следующего кадра.
json at_stop(const json& anchor, const json& later) {
    auto row = later;
    const auto& id = anchor.at("wanted").at("robot");
    for (auto k : {"held", "occupants"}) {
        const auto& entries = anchor.at(k);
        const auto own = std::ranges::find_if(entries, [&](const auto& entry) { return entry.at("robot") == id; });
        REQUIRE(own != entries.end());
        row[k].push_back(*own);
    }
    row["map"] = anchor.at("map");
    row["wanted"] = anchor.at("wanted");
    row["peers"] = json::array();
    if (later.contains("peer")) row["peers"].push_back(later.at("peer"));
    return row;
}
} // namespace

TEST_CASE("B30: a following reservation cannot start or renew the crossing deadline",
          "[route-request][crossing-turn]") {
    const auto& first = saved("4978");
    Turn scene("4978");
    const auto started = scene.choose();
    REQUIRE(started.action == Action::Wait);
    unsigned verified = 0;
    for (const auto& row : first.at("later")) {
        if (!row.contains("peer")) continue;
        const auto line = row.at("line").get<unsigned>();
        CAPTURE(line);
        const auto next = at_stop(first, row);
        following_test::Frame frame("", &next);
        const auto& id = scene.id;
        const auto& status = frame.robots.at(id);
        const auto base = std::ranges::find(frame.held, id, &ProtectedRoute::robot);
        REQUIRE(base != frame.held.end());
        const auto age = row.at("peer").at("age").get<Time>();
        const MoveObservation observed{frame.graph, *base, status, frame.moves.at(id), status.mission_id(),
                                       frame.steps.at(id), frame.now - age, age};
        const auto motion = observed.motion(scene.planner.forecast, DetourTiming::limits.max_sample_age);
        const auto now = scene.start + std::chrono::milliseconds(frame.now - scene.now);
        const DetourTiming timing{scene.planner, [&](const auto&) { return motion; }, now};
        const auto links = frame.queue();
        REQUIRE(links.size() == 1);
        const RouteRequest request{frame.graph, frame.fleet, frame.held, frame.wanted, scene.via};
        const auto check = request.before_turn(links.front(), timing, {});
        const FollowingReview::Input input{frame.graph, scene.window, frame.wanted, scene.via, links,
            now, started.until, true, false, 0, true, check};
        const auto result = scene.review.choose(input);
        REQUIRE(result.action == (line == 5185 ? Action::Sync : Action::Wait));
        CHECK(result.edges == 0);
        CHECK(result.until <= started.until);
        if (line == 5034 || line == 5162) {
            REQUIRE_FALSE(check.clear_after_exit);
            CHECK(FollowingReview{}.choose(input).action == Action::NotApplicable);
            auto copy = scene.review;
            auto next_order = links;
            ++next_order.front().revision;
            auto changed = input;
            changed.chain = next_order;
            CHECK(copy.choose(changed).action == Action::NotApplicable);
        }
        ++verified;
    }
    CHECK(verified == 4);
}

TEST_CASE("B30: only the new snapshot can reopen an exit after the request",
          "[route-request][release-gap]") {
    unsigned checks = 0;
    for (const auto& anchor : {"4978", "6350"}) {
        const auto& first = saved(anchor);
        for (const auto& row : first.at("later")) {
            if (row.contains("peer")) continue;
            const auto line = row.at("line").get<int>();
            CAPTURE(line);
            const auto next = at_stop(first, row);
            following_test::Frame s("", &next);
            const auto here = s.wanted.reached;
            auto through = [&](std::initializer_list<std::string> names) {
                auto p = s.wanted;
                p.nodes.resize(here + 1);
                p.edges.resize(here);
                for (const auto& name : names) {
                    const auto to = s.graph.node_index.at(name);
                    const auto it = std::ranges::find_if(s.graph.edges,
                        [&](const auto& edge) { return edge.from == p.nodes.back() && edge.to == to; });
                    REQUIRE(it != s.graph.edges.end());
                    p.edges.push_back(it - s.graph.edges.begin());
                    p.nodes.push_back(to);
                }
                return FixedRouteGate{}.check(s.graph, s.fleet, s.held, p).granted;
            };
            if (line < 6350) {
                CHECK(through({"n007","n027"}) == (line == 5200 || line == 5828));
                CHECK(through({"n007","n018","n006"}) == (line == 5828));
            } else {
                CHECK(through({"n040","n008","n050"}) == (line == 6434));
                CHECK_FALSE(through({"n040","n008","n070","n069"}));
            }
            ++checks;
        }
    }
    CHECK(checks == 6);
}
