#include "missions/following/FollowingReview.hpp"
#include "traffic/GroupDetour.hpp"
#include "unit_tests/FollowingScene.hpp"

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using Json = nlohmann::json;
using Action = FollowingReview::Action;
using Reason = RouteRequest::Reason;
using State = FollowingQueue::State;
using Tick = FollowingReview::Tick;

const Json& saved(const char* pass) {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_boundary.json";
    static const auto frames = Json::parse(std::ifstream(file));
    return frames.at(pass);
}

// Серия A после B37. В FollowingScene ключ B25 обозначает ту же карту v10.
// Источники State и прогресса указаны отдельно, чтобы сохранить порядок прихода.
struct Boundary : following_test::Frame {
    TimedDetourPlanner planner{graph, 1.};
    const GrantWindow& window = planner.grant_window;
    const Tick start{100s};
    Tick tick = start;
    const std::string leader{"amr-05"};
    const Json& row;
    std::optional<DetourWait> wait;
    routing::Route via;
    FollowingReview review;
    std::vector<ReadyPassage> opposing;

    explicit Boundary(const char* pass = "183") : Frame("", &saved(pass)), row(saved(pass)) {
        const auto& prior = row.at("prior_wait");
        if (prior.is_null()) return;
        wait.emplace(DetourWait{prior.at("route"), prior.at("blocker"), prior.at("base"),
            prior.at("reached"), tick + std::chrono::milliseconds(prior.at("left_ms").get<Time>()),
            prior.at("reason")});
        wait->confirmed_exit = prior.at("confirmed_exit");
        const auto& detour = row.at("gate").at("detour");
        detour.at("nodes").get_to(via.nodes);
        detour.at("edges").get_to(via.edges);
        detour.at("seconds").get_to(via.seconds);
    }

    auto& owner() {
        auto it = std::ranges::find(held, leader, &ProtectedRoute::robot);
        REQUIRE(it != held.end());
        return *it;
    }

    // В 184 №6 уже получила команду. Для проверки альтернативы сохраняем
    // её прежнюю base. У остальных пяти роботов резервы не изменились.
    void receive_state() {
        Boundary next("184");
        for (const auto& base : next.held) {
            if (base.robot == wanted.robot) continue;
            const auto it = std::ranges::find(held, base.robot, &ProtectedRoute::robot);
            REQUIRE(it != held.end());
            REQUIRE(Json(*it) == Json(base));
        }
        fleet = next.fleet;
        robots.at(leader) = next.robots.at(leader);
        now = next.now;
        tick += 6261us;
    }

    DetourTiming timing() const {
        return {planner, [this](const ProtectedRoute& base) {
            if (row.at("observations").contains(base.robot)) return replay::read_motion(row, base);
            return DetourObservation{};
        }, tick, wait ? &*wait : nullptr, [this](auto) { return !opposing.empty(); }};
    }

    GateResult gate() const {
        routing::Router router(graph, 1.);
        const auto forecast = timing();
        return FixedRouteGate{}.plan_extension(graph, fleet, held, wanted,
            [&](auto node) { return !window.is_junction(node); }, &router, &forecast, false, &window);
    }

    RouteRequest::Check check(const FollowingQueue::Link& link) const {
        return RouteRequest{graph, fleet, held, wanted, via}.before_turn(link, timing(), opposing);
    }

    FollowingReview::Choice choose(bool safe = true) {
        const auto chain = queue();
        REQUIRE(chain.size() == 1);
        const auto request = check(chain.front());
        const auto deadline = wait ? std::optional{wait->until} : std::nullopt;
        return review.choose({graph, window, wanted, via, chain, tick, deadline,
                              safe, false, 0, true, request});
    }
};

TEST_CASE("A 169, 183 and 184: reconcile the leader before considering a reversal",
          "[following-boundary][following-choice]") {
    Boundary early("169");
    const auto start = early.gate();
    REQUIRE(start.wait);
    CHECK(start.wait->confirmed_exit);
    CHECK(start.wait->until == early.start + 10s);
    const auto moving = early.queue();
    REQUIRE(moving.size() == 1);
    CHECK(moving.front().state == State::Moving);
    CHECK(moving.front().direction == FollowingQueue::Direction::Other);
    CHECK(moving.front().recheck_at == "n054");

    Boundary split;
    REQUIRE(split.wait);
    CHECK(start.wait->blocker_key == split.wait->blocker_key);
    CHECK(start.wait->blocker_reached == split.wait->blocker_reached);
    CHECK(split.wait->until == split.start + 9305ms);
    REQUIRE_FALSE(split.window.is_junction(split.wanted.nodes.at(split.wanted.reached)));
    REQUIRE(split.row.at("can_wait").at("33") == true);
    const auto& group = split.row.at("group_stop");
    std::optional<following_test::Passage> limit{{.first=group.at("first"), .edge_limit=group.at("edge_limit"),
        .lead_robot=group.at("lead_robot"), .contested_edge=group.at("contested_edge").get<std::size_t>()}};
    REQUIRE(FollowingReview::allows_review(limit, split.row.at("window_edges").get<std::size_t>()));
    const auto proposed = split.gate();
    REQUIRE(proposed.granted);
    REQUIRE(proposed.detour);
    CHECK(proposed.detour->edges == split.via.edges);
    const auto chain = split.queue();
    REQUIRE(chain.size() == 1);
    const auto& head = chain.front();
    REQUIRE(head.state == State::OutOfSync);
    CHECK(head.occupied == "n005");
    CHECK(head.progress == "n054");
    CHECK_FALSE(head.adjacent_update);
    REQUIRE(head.boundary_update);
    CHECK(Json(head).at("boundary_update") == true);
    CHECK(head.revision == 2);
    REQUIRE(split.check(head).reason == Reason::BoundarySync);
    const auto result = split.choose();
    REQUIRE(result.action == Action::Sync);
    CHECK(result.direct_ms == 16554);
    CHECK(result.detour_ms == 60626);
    CHECK(result.peer == split.leader);
    CHECK(result.edges == 0);
    CHECK(result.until == split.start + 1s);
    CHECK(split.review.deadline(split.wanted) == split.wait->until);

    split.receive_state();
    const auto after = split.queue();
    REQUIRE(after.size() == 1);
    CHECK_FALSE(after.front().boundary_update);
    CHECK(after.front().state == State::WaitingBase);
    CHECK(after.front().occupied == "n054");
    CHECK(split.check(after.front()).reason == Reason::None);
    CHECK(split.choose().action == Action::NotApplicable);
    // Даже при свободном входе нельзя занять выход вместе с ведущим.
    CHECK_FALSE(FollowingReview::approach(split.graph, split.fleet, split.held, split.wanted, 2).granted);
    const auto resumed = split.gate();
    INFO(resumed.reason);
    REQUIRE(resumed.detour);
    CAPTURE(resumed.detour->nodes, resumed.detour->seconds);
    REQUIRE(resumed.detour->nodes.size() >= 3);
    CHECK(split.graph.nodes.at(resumed.detour->nodes[1]).id == "n005");
    CHECK(split.graph.nodes.at(resumed.detour->nodes[2]).id == "n004");
    CHECK_FALSE(std::ranges::contains(resumed.detour->nodes, split.owner().nodes.back()));
    split.via = *resumed.detour;
    CHECK(split.choose().action == Action::NotApplicable);
}

TEST_CASE("A pending exit does not change a disjoint prefix for an independent robot",
          "[following-boundary][following-choice]") {
    Boundary scene;
    const auto it = std::ranges::find(scene.held, "amr-02", &ProtectedRoute::robot);
    REQUIRE(it != scene.held.end());
    // Контрольный вариант. К известной base добавляем два ребра шага №12
    // из строки 847. Прогресс остальных роботов оставляем на проходе 183.
    auto other = *it;
    REQUIRE(other.nodes.back() == 24);
    other.nodes.insert(other.nodes.end(), {50, 25});
    other.edges.insert(other.edges.end(), {85, 86});
    const auto check = [&] {
        return FollowingReview::approach(scene.graph, scene.fleet, scene.held, other, 3);
    };
    const auto before = check();
    REQUIRE(before.granted);
    REQUIRE(scene.choose().action == Action::Sync);
    CHECK_FALSE(scene.review.deadline(other));
    const auto after = check();
    CHECK(after.granted);
    CHECK(after.released_nodes == before.released_nodes);
}

TEST_CASE("Boundary reconciliation does not renew either deadline", "[following-boundary][following-choice]") {
    Boundary scene;
    SECTION("State arrives before progress") {
        scene.receive_state();
        Boundary before("169");
        scene.owner().reached = before.owner().reached;
        scene.moves.at(scene.leader) = before.moves.at(scene.leader);
        const auto chain = scene.queue();
        REQUIRE(chain.size() == 1);
        REQUIRE(chain.front().boundary_update);
        CHECK(scene.check(chain.front()).reason == Reason::BoundarySync);
    }
    SECTION("The old deadline wins") { scene.wait->until = scene.tick + 80ms; }
    SECTION("The sync budget wins") {}
    const auto original = scene.wait->until;
    const auto until = std::min(original, scene.tick + 1s);
    const auto first = scene.choose();
    REQUIRE(first.action == Action::Sync);
    CHECK(first.until == until);
    scene.tick = until - 1ms;
    CHECK(scene.choose().until == until);
    for (const auto now : {until, until + 50ms, original + 1s}) {
        scene.tick = now;
        const auto stopped = scene.choose();
        CHECK(stopped.action == Action::Unconfirmed);
        CHECK(stopped.edges == 0);
        CHECK(stopped.peer == scene.leader);
        CHECK(stopped.until == Tick{});
        CHECK(scene.review.deadline(scene.wanted) == original);
    }
}

TEST_CASE("Loss of the second message does not release a pending reversal",
          "[following-boundary][following-choice]") {
    Boundary scene;
    REQUIRE(scene.choose().action == Action::Sync);
    const auto advance = [&](auto elapsed) {
        scene.now += elapsed.count();
        scene.tick += elapsed;
    };
    advance(1000ms);
    REQUIRE(scene.choose().action == Action::Unconfirmed);
    advance(std::chrono::milliseconds(DetourTiming::state_interval));
    REQUIRE(scene.queue().front().state == State::Unknown);
    const auto stale = scene.choose();
    CHECK(stale.action == Action::Unconfirmed);
    CHECK(stale.peer == scene.leader);
    CHECK(stale.until == Tick{});
    CHECK(stale.edges == 0);
    SECTION("A new owner cannot inherit the hold") {
        scene.owner().key += "-new";
        CHECK(scene.choose().action == Action::NotApplicable);
    }
    SECTION("A late matching State clears the hold") {
        const auto now = scene.now;
        scene.receive_state();
        scene.now = now;
        *scene.robots.at(scene.leader).mutable_last_state_at() =
            google::protobuf::util::TimeUtil::MillisecondsToTimestamp(now);
        CHECK(scene.choose().action == Action::NotApplicable);
        advance(std::chrono::milliseconds(DetourTiming::state_interval + 1));
        CHECK(scene.choose().action == Action::NotApplicable);
    }
}

TEST_CASE("A fresh matching departure is required for a boundary sync", "[following-boundary][route-request]") {
    Boundary scene;
    auto& state = scene.robots.at(scene.leader);
    SECTION("No prior wait") { scene.wait.reset(); }
    SECTION("Unconfirmed exit") { scene.wait->confirmed_exit = false; }
    SECTION("Different route") { scene.wait->route_key += "-old"; }
    SECTION("Different leader") { scene.wait->blocker = "unrelated"; }
    SECTION("Different step") { scene.wait->blocker_key += "-old"; }
    SECTION("Different edge") { --scene.wait->blocker_reached; }
    SECTION("Different revision") { scene.wait->blocker_order = DetourOrder{10, 1}; }
    SECTION("Other command") { state.mutable_observed_order()->set_update_id(3); }
    SECTION("Pending command") { scene.sending.insert(scene.leader); }
    SECTION("Paused") { state.set_paused(true); }
    SECTION("Safety stop") { state.mutable_safety()->set_field_violation(true); }
    SECTION("Stopped short of the end") { state.mutable_pose()->set_x(state.pose().x() + 1.); }
    SECTION("Old State") { scene.now += DetourTiming::state_interval; }
    SECTION("Different exit") {
        // Проходим через n029 и возвращаемся. Первый выезд уже другой.
        const auto next = scene.wanted.reached + 1;
        scene.wanted.edges.insert(scene.wanted.edges.begin() + next, {11, 10});
        scene.wanted.nodes.insert(scene.wanted.nodes.begin() + next + 1, {15, 2});
    }
    SECTION("Opposing robot") { scene.opposing.push_back({scene.wanted, {}}); }
    SECTION("The stop is unsafe") {
        CHECK(scene.choose(false).action == Action::NotApplicable);
        CHECK_FALSE(scene.review.deadline(scene.wanted));
        return;
    }
    const auto chain = scene.queue();
    REQUIRE(chain.size() == 1);
    CHECK(scene.check(chain.front()).reason == Reason::None);
    CHECK(scene.choose().action != Action::Sync);
    CHECK_FALSE(scene.review.deadline(scene.wanted));
}
} // namespace
