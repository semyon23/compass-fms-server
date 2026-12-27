#include "unit_tests/FollowingScene.hpp"
#include "missions/following/FollowingRelease.hpp"
#include "missions/following/FollowingReview.hpp"
#include "traffic/GroupDetour.hpp"
#include "traffic/GroupPassage.hpp"

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using Clock = FollowingReview::Tick;
using Action = FollowingReview::Action;
using State = FollowingQueue::State;
using Direction = FollowingQueue::Direction;
using json = nlohmann::json;

const json& sample(const char* key) {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_departure.json";
    static const auto frames = json::parse(std::ifstream(file));
    return frames.at(key);
}

struct Departure : following_test::Frame {
    const json& row;
    GrantWindow window{graph, 1.};
    routing::Route via;
    const Clock start{100s};
    Clock now = start;
    FollowingReview hold;

    explicit Departure(const char* name) : Frame("", &sample(name)), row(sample(name)) {
        const auto& detour = row.at("via");
        detour.at("nodes").get_to(via.nodes);
        detour.at("edges").get_to(via.edges);
        detour.at("seconds").get_to(via.seconds);
    }

    auto compare(bool available, bool safe = true, std::optional<Clock> end = {}) {
        const auto links = queue();
        return hold.choose({graph, window, wanted, via, links, now, end, safe, false, 0, available});
    }

    // В журнале ведомый уже уехал. В варианте с ожиданием возвращаем только
    // его исходную позицию и base. Данные остальных участников не меняем.
    void restore_waiting_robot() {
        const auto& later = row.at("released");
        auto self = *std::ranges::find(held, wanted.robot, &ProtectedRoute::robot);
        auto own = *std::ranges::find(fleet, wanted.robot, &TrafficOccupant::robot);
        later.at("held").get_to(held);
        later.at("occupants").get_to(fleet);
        held.push_back(self);
        fleet.push_back(own);
    }

    void update(std::size_t i) {
        const auto& e = row.at("events").at(i);
        const auto id = row.at("peers").front().at("robot").get<std::string>();
        auto& base = *std::ranges::find(held, id, &ProtectedRoute::robot);
        auto& owner = *std::ranges::find(fleet, id, &TrafficOccupant::robot);
        auto& s = robots.at(id);
        auto& move = moves.at(id);
        now = start + std::chrono::milliseconds(e.at("delta").get<int>());
        base.reached = e.at("sequence").get<unsigned>() / 2;
        const auto count = base.reached + e.at("remaining").get<unsigned>();
        paths.at(id).reached = base.reached;
        const auto& plan = paths.at(id);
        REQUIRE(count <= plan.edges.size());
        base.edges.assign(plan.edges.begin(), plan.edges.begin() + count);
        base.nodes.assign(plan.nodes.begin(), plan.nodes.begin() + count + 1);
        const auto& node = graph.nodes.at(base.nodes.at(base.reached));
        REQUIRE(e.at("node") == node.id);
        owner.node = node.id;
        owner.pose->sequence = 2 * base.reached;
        s.set_last_node_id(node.id);
        s.set_driving(e.at("driving").get<bool>());
        owner.pose->x = e.at("x").get<double>();
        owner.pose->y = e.at("y").get<double>();
        s.mutable_pose()->set_x(owner.pose->x);
        s.mutable_pose()->set_y(owner.pose->y);
        s.mutable_observed_order()->set_node_sequence(owner.pose->sequence);
        s.mutable_observed_order()->set_update_id(e.at("update").get<unsigned>());
        move.set_last_node_index(base.reached);
        move.set_last_node_id(node.id);
        move.set_released_nodes(count + 1);
        move.set_base_requested(e.at("request").get<bool>());
        move.set_waiting_for_release(move.base_requested());
        move.set_revision(s.observed_order().update_id());
        move.set_confirmed_revision(move.revision());
    }
};

TEST_CASE("Following never replaces an agreed exit or crosses the approach limit",
          "[following-departure][following-limit]") {
    using Passage = following_test::Passage;
    std::optional<Passage> group;
    const auto may_check = [&](std::size_t edges) { return FollowingReview::allows_review(group, edges); };
    CHECK(may_check(2));
    group = Passage{.edge_limit = 2, .contested_edge = 3};
    CHECK(may_check(0)); // До выбора окна можно проверить только безопасный подъезд.
    CHECK(may_check(2));
    CHECK_FALSE(may_check(3));
    group->contested_edge = 2;
    CHECK_FALSE(may_check(2)); // Остановка у самого встречного ребра.
    group->contested_edge.reset(); // Намерение на следующем шаге. Лимит остаётся.
    CHECK(may_check(2));
    CHECK_FALSE(may_check(3));
    group->edge_limit = 0;
    CHECK_FALSE(may_check(1));
    group->edge_limit = 2;
    for (auto field : {&Passage::first, &Passage::peer, &Passage::merge, &Passage::joint,
                       &Passage::order, &Passage::retained_order, &Passage::peer_stop}) {
        (*group).*field = true;
        CHECK_FALSE(may_check(0));
        CHECK_FALSE(may_check(2));
        (*group).*field = false;
    }
    group->lead_robot = "first";
    CHECK_FALSE(may_check(2));
    group->lead_robot.clear();
    group->shared.set(0);
    CHECK_FALSE(may_check(2));
}

TEST_CASE("A first base waits only when a detour has a usable exit", "[following-departure][following-first]") {
    for (auto name : {"B27-8-847", "B28-8-846"}) {
        CAPTURE(name);
        Departure s(name);
        REQUIRE(s.row.at("first") == true);
        REQUIRE(s.row.at("window") == 2);
        REQUIRE(s.wanted.reached == 0);
        const auto links = s.queue();
        REQUIRE(links.size() == 1);
        const auto& head = links.front();
        CHECK(head.direction == Direction::Same);
        CHECK(head.state == State::Moving);
        CHECK_FALSE(head.arriving);
        CHECK(head.target == "n045");
        CHECK(head.recheck_at == "n044");
        CHECK_FALSE(s.window.is_junction(s.wanted.nodes[0]));
        CHECK(s.window.is_junction(s.wanted.nodes[1]));
        const auto prefix = FollowingRelease{s.graph,s.window,s.fleet,s.held,s.wanted,head};
        CHECK_FALSE(prefix.propose([](auto){return true;}, [](auto){return false;}).granted);
        REQUIRE_FALSE(s.row.at("closed").empty());
        for (const auto& closed : s.row.at("closed")) {
            s.now = s.start + std::chrono::milliseconds(closed[1].get<int>());
            CHECK(closed[2] == 0);
            CHECK(s.compare(false).action != Action::Wait);
            CHECK_FALSE(s.hold.deadline(s.wanted));
        }
        s.now = s.start;
        CHECK(s.compare(true, false).action == Action::NotApplicable);
        const auto choice = s.compare(true);
        CAPTURE(choice.direct_ms, choice.detour_ms);
        REQUIRE(choice.action == Action::Wait);
        CHECK(choice.until == s.start + 10s);
        s.update(0);
        REQUIRE(s.queue()[0].state == State::Stopped);
        CHECK(s.queue()[0].arriving);
        const auto gap = s.compare(true);
        REQUIRE(gap.action == Action::Sync);
        CHECK(gap.until == s.now + 1s);
        s.update(1);
        REQUIRE(s.queue()[0].state == State::WaitingBase);
        CHECK(s.compare(true).until == choice.until);
        s.update(2);
        CHECK(s.compare(true).until == gap.until);
        s.update(3);
        REQUIRE(s.queue()[0].state == State::Moving);
        CHECK(s.compare(true).until == choice.until);
        // Пока ведущий в n044, нет безопасной остановки за перекрёстком.
        const auto check = [&] {
            auto q = s.queue();
            REQUIRE_FALSE(q.empty());
            return FollowingRelease{s.graph,s.window,s.fleet,s.held,s.wanted,q.front()}.propose(
                [](auto) { return true; }, [](auto) { return false; });
        };
        CHECK_FALSE(check().granted);
        s.restore_waiting_robot();
        s.update(4);
        const auto next = check();
        REQUIRE(next.granted);
        CHECK(s.graph.nodes.at(s.wanted.nodes[next.released_nodes - 1]).id == "n044");
        const auto q = s.queue();
        const auto go = s.hold.choose({s.graph,s.window,s.wanted,s.via,q,s.now,{},false,true,
            next.released_nodes - 1,false});
        CHECK(go.action == Action::Approach);
        CHECK(go.until == choice.until);
        CHECK(s.held.back().edges.empty());
    }
}

TEST_CASE("Existing crossings and short queues keep their evidence", "[following-departure]") {
    for (auto name : {"B22-4-521","B22-4-740","A22-4-662","A22-4-804"}) {
        CAPTURE(name);
        Departure s(name);
        const auto q = s.queue();
        REQUIRE_FALSE(q.empty());
        const auto pass = s.row.at("pass").get<int>();
        if (pass == 740) {
            REQUIRE(q.size() == 1);
            CHECK(q.front().direction == Direction::Other);
            CHECK(q.front().target == "n012");
            const auto result = s.compare(true);
            CHECK(result.detour_ms < result.direct_ms);
            CHECK(result.action == Action::Detour);
            continue;
        }
        REQUIRE(q.size() == 2);
        CHECK(q[0].state == State::WaitingBase);
        CHECK(q[0].direction == Direction::Same);
        CHECK(q[1].state == State::Moving);
        CHECK(q[1].direction == Direction::Other);
        CHECK(q[1].recheck_at == (pass == 521 ? "n062" : pass == 662 ? "n065" : "n055"));
        CHECK_FALSE(s.hold.group_deadline({s.graph,s.window,s.wanted,s.via,q,s.now,{},true,false},
            *std::ranges::find(s.held,q[0].robot,&ProtectedRoute::robot)));
        CHECK(s.compare(true).action == Action::Wait);
    }
}

struct Crossing : Departure {
    std::vector<ReadyPassage> ready;
    ReadyPassage self;
    DetourObservation motion;
    ProtectedRoute* leader{};

    explicit Crossing(const char* name) : Departure(name) {
        const auto q = queue();
        REQUIRE(q.size() == 1);
        leader = &*std::ranges::find(held, q.front().robot, &ProtectedRoute::robot);
        self = {wanted, {row.at("rank"),row.at("wait_ms")}};
        const auto& obs = row.at("motion");
        motion.fresh = obs.at("fresh");
        motion.moving_order = DetourOrder{obs.at("moving_order").at("map_version"),
                                          obs.at("moving_order").at("revision")};
        motion.confirmed_exit_edges = obs.at("confirmed_exit_edges");
        for (const auto& peer : row.at("approaches")) {
            auto path = peer.at("path").get<ProtectedRoute>();
            std::vector<std::string> tail;
            for (auto i = path.reached; i < path.nodes.size(); ++i)
                tail.push_back(graph.nodes[path.nodes[i]].id);
            for (auto i = wanted.reached; i < wanted.edges.size(); ++i) {
                if (!reverse_at_entry(tail, graph.nodes[wanted.nodes[i]].id,
                                           graph.nodes[wanted.nodes[i + 1]].id)) continue;
                ready.push_back({path, {peer.at("rank"),peer.at("wait_ms")}});
                break;
            }
        }
    }

    auto compare_group(std::optional<Clock> end = {}) {
        const auto links = queue();
        const auto until = hold.group_deadline({graph,window,wanted,via,links,now,end,true,false}, *leader);
        REQUIRE(until);
        return group_detour(window, self, via, row.at("window"), *leader, motion, ready, now,
            [](auto){return true;}, nullptr, nullptr, until);
    }
};

TEST_CASE("Choose the common passage before a longer detour", "[following-departure][following-group]") {
    for (auto name : {"B27-3-509","B28-3-508"}) {
        CAPTURE(name);
        Crossing s(name);
        REQUIRE(s.ready.size() == 1);
        CHECK(s.ready.front().path.robot == "amr-05");
        CHECK_FALSE(s.window.is_junction(s.wanted.nodes[s.wanted.reached]));
        const auto turn = s.compare_group();
        REQUIRE(turn);
        CHECK(turn->until == s.start + 10s);
        CHECK(turn->direct.finish == 64034);
        CHECK(turn->peers_first.finish == 78914);
        CHECK(turn->detour.finish == 73461);
        CHECK(s.graph.nodes.at(turn->first().nodes.back()).id == "n055");
        CHECK(turn->first().key == s.wanted.key);
        CHECK(turn->direct.beats(turn->detour));
        CHECK(turn->direct.beats(turn->peers_first));
        CHECK(turn->review(s.graph,s.fleet,s.held,s.motion,s.now) == GroupTurn::Next::Hold);
        CHECK_FALSE(s.compare_group(s.now));
        const auto earlier = s.compare_group(s.now + 400ms);
        REQUIRE(earlier);
        CHECK(earlier->until == s.now + 400ms);
    }
}

TEST_CASE("A last-edge stop needs position, the same order and the original deadline",
          "[following-departure][following-first]") {
    Departure s("B28-8-846");
    const auto id = s.queue().front().robot;
    const auto before = s.robots.at(id);
    REQUIRE(s.compare(true).action == Action::Wait);
    s.update(0);
    auto& robot = s.robots.at(id);
    SECTION("a regular stop before the end does not justify a new wait") {
        *robot.mutable_pose() = before.pose();
        CHECK_FALSE(s.queue()[0].arriving);
        CHECK(s.compare(true).action == Action::NotApplicable);
    }
    SECTION("pause and safety override the clock") {
        robot.set_paused(true);
        CHECK(s.compare(true).action == Action::NotApplicable);
        robot.set_paused(false);
        robot.mutable_safety()->set_field_violation(true);
        CHECK(s.compare(true).action == Action::NotApplicable);
    }
    SECTION("no progress for a second") {
        auto gap = s.compare(true);
        REQUIRE(gap.action == Action::Sync);
        s.now = gap.until;
        CHECK(s.compare(true).action == Action::Expired);
        CHECK(s.hold.expired(s.wanted, s.now));
        s.update(3);
        s.now = gap.until + 1ms;
        CHECK(s.compare(true).action == Action::Expired);
    }
    SECTION("State reached the end before the reservation advanced") {
        const auto limit = s.compare(true).until;
        const auto held = s.held;
        const auto move = s.moves.at(id);
        s.update(1);
        s.held = held;
        s.moves.at(id) = move;
        const auto q = s.queue();
        REQUIRE_FALSE(q.empty());
        CHECK(q.front().state == State::OutOfSync);
        CHECK(q.front().adjacent_update);
        CHECK(s.compare(true).action == Action::Sync);
        CHECK(s.compare(true).until == limit);
        CHECK(s.held == held);
    }
    SECTION("the new base was accepted between two reviews") {
        const auto gap = s.compare(true);
        s.update(2);
        CHECK(s.compare(true).action == Action::Sync);
        CHECK(s.compare(true).until == gap.until);
    }
}

TEST_CASE("A shared passage waits for evidence at the last conflict",
          "[following-departure][following-group]") {
    using Next = GroupTurn::Next;
    for (auto name : {"B27-3-509", "B28-3-508"}) {
        CAPTURE(name);
        Crossing s(name);
        auto turn = s.compare_group();
        REQUIRE(turn);
        const auto deadline = turn->until;
        auto& owner = *std::ranges::find(s.fleet, s.leader->robot, &TrafficOccupant::robot);
        const auto review = [&] {
            return turn->review(s.graph, s.fleet, s.held, s.motion, s.now);
        };
        REQUIRE(s.row.at("positions").size() == 4);
        for (const auto& pos : s.row.at("positions")) {
            s.now = s.start + std::chrono::milliseconds(pos.at("delta").get<int>());
            const auto prior = owner;
            pos.at("occupant").get_to(owner);
            const auto index = pos.at("reached").get<std::size_t>();
            if (index == turn->leave) {
                // Проверяем оба порядка доставки сообщений на одном снимке.
                s.motion.confirmed_exit_edges = 0;
                CHECK(review() == Next::Hold);
                owner = prior;
                s.leader->reached = index;
                CHECK(review() != Next::Grant);
                pos.at("occupant").get_to(owner);
            }
            s.leader->reached = index;
            s.motion.confirmed_exit_edges = s.leader->edges.size() - index;
            CHECK(review() == (index < turn->leave ? Next::Hold : Next::Grant));
            CHECK(turn->until == deadline);
        }
        REQUIRE(s.leader->reached == turn->leave);
        CHECK(owner.node == "n044");
        CHECK(s.now < deadline);
        // Новый резерв другого участника перекрывает уже выбранный выход.
        auto& other = *std::ranges::find(s.held, "amr-06", &ProtectedRoute::robot);
        const auto old = other;
        const auto& original = s.row.at("approaches").front().at("path");
        original.get_to(other);
        CHECK(review() == Next::Replan);
        other = old;
        CHECK(review() == Next::Grant);
        s.now = deadline;
        CHECK(review() == Next::Replan);
    }
}

TEST_CASE("A following proposal cannot replace priority or invent a clear exit",
          "[following-departure][following-group]") {
    Crossing s("B28-3-508");
    SECTION("no movement confirmation") {
        s.motion.moving_order.reset();
        CHECK_FALSE(s.compare_group());
    }
    SECTION("not enough confirmed edges to clear the crossing") {
        s.motion.confirmed_exit_edges = 2;
        CHECK_FALSE(s.compare_group());
    }
    SECTION("the other mission has priority") {
        s.ready.front().rank.score = s.self.rank.score + 1;
        CHECK_FALSE(s.compare_group());
    }
    SECTION("there is no legal stop after the crossing") {
        CHECK_FALSE(group_detour(s.window, s.self, s.via, 4, *s.leader, s.motion, s.ready, s.start,
            [](auto){return false;}, nullptr, nullptr, s.start + 10s));
    }
    SECTION("an outdated link or an unsafe waiting place cannot start a clock") {
        auto links = s.queue();
        FollowingReview::Input in{s.graph,s.window,s.wanted,s.via,links,s.start,{},false,false};
        CHECK_FALSE(s.hold.group_deadline(in, *s.leader));
        in.safe_here = true;
        in.detour_available = false;
        CHECK_FALSE(s.hold.group_deadline(in, *s.leader));
        in.detour_available = true;
        links[0].key += "-stale";
        CHECK_FALSE(s.hold.group_deadline(in, *s.leader));
    }
}
} // namespace
