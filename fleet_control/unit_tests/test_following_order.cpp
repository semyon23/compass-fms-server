#include "missions/following/FollowingOrder.hpp"
#include "missions/PassageOrder.hpp"
#include "traffic/GroupPassage.hpp"
#include "traffic/TrafficPassages.hpp"
#include "unit_tests/FollowingScene.hpp"

namespace {
using namespace traffic;
using namespace std::chrono_literals;
using json = nlohmann::json;
using Action = FollowingReview::Action;
using Best = FollowingOrder::Decision::Best;

const json& captured() {
    const auto file = std::filesystem::path(__FILE__).parent_path() / "fixtures/following_order.json";
    static const auto data = json::parse(std::ifstream(file));
    return data.at("B29-3-512");
}

struct Crossing : following_test::Frame {
    const json& row = captured();
    GrantWindow window{graph, 1.};
    std::vector<FollowingQueue::Link> links;
    routing::Route detour;
    std::vector<ReadyPassage> waiting;
    DetourObservation motion;
    PassageOrder memory;
    ProtectedRoute* leader{};
    FollowingReview review;
    FollowingReview::Tick tick{100s};
    std::optional<FollowingReview::Tick> cap;
    bool safe = true;
    std::size_t grant{};

    Crossing() : Frame("", &captured()) {
        const auto& group = row.at("initial");
        const auto& issued = row.at("issued");
        const auto& context = row.at("context");
        REQUIRE(group.at("pass") == 392);
        REQUIRE(issued.at("pass") == group.at("pass"));
        REQUIRE(context.at("pass") == 512);
        REQUIRE(group.at("order").size() == 4);
        const auto first = issued.at("held").get<ProtectedRoute>();
        DepartureOrder order{.map=first.map, .version=first.version, .epoch=1, .checked_exits=true};
        for (auto index : group.at("order").get<std::vector<std::size_t>>()) {
            const auto& member = group.at("members").at(index);
            const auto route = group.at("paths").at(index).get<ProtectedRoute>();
            const auto checked = member.at("checked_edges").get<std::size_t>();
            REQUIRE(member.at("robot") == route.robot);
            REQUIRE(checked > 0);
            auto edges = member.at("edges").get<std::vector<std::uint32_t>>();
            REQUIRE(edges.size() >= checked);
            edges.resize(checked);
            order.sequence.push_back({route.robot, route.key, route.reached, edges});
            REQUIRE(order.sequence.back().matches(route));
        }
        memory.begin(1, [](const auto&) { return true; });
        REQUIRE(memory.issued(order, first, issued.at("revision")));
        PassageOrder::Bases current;
        for (const auto& p : held) current.emplace(p.robot, p);
        memory.sync(current);
        REQUIRE(memory.view().in_group(wanted));
        for (const auto& peer : row.at("waiting")) {
            auto path = peer.at("path").get<ProtectedRoute>();
            REQUIRE(current.at(path.robot).edges.size() == path.reached);
            REQUIRE(current.at(path.robot).key == path.key);
            waiting.push_back({path, {peer.at("rank"), peer.at("wait_ms")}, PassageCredit{1,peer.at("passed")}});
        }
        links = queue();
        REQUIRE(links.size() == 1);
        REQUIRE(json(links) == row.at("following"));
        const auto pos = std::ranges::find(held, links.front().robot, &ProtectedRoute::robot);
        REQUIRE(pos != held.end());
        leader = &*pos;
        motion = replay::read_motion(context, *leader);
        const auto& via = context.at("gate").at("detour");
        via.at("nodes").get_to(detour.nodes);
        via.at("edges").get_to(detour.edges);
        via.at("seconds").get_to(detour.seconds);
        context.at("window_edges").get_to(grant);
        REQUIRE(grant == 4);
        REQUIRE(context.at("group_stop").at("clearance") == true);
        REQUIRE(context.at("prior_wait").is_null());
        TrafficPassages claims;
        for (const auto& path : row.at("paths")) {
            auto i = std::size_t{};
            for (auto n : path.at("nodes").get<std::vector<std::uint32_t>>())
                claims.add(graph.map_id, graph.nodes.at(n).id, path.at("robot").get_ref<const std::string&>(),
                    i++ < path.at("released").get<std::size_t>() ?
                        TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
        }
        const auto stop = wanted.nodes.at(wanted.reached);
        REQUIRE_FALSE(window.is_junction(stop));
        REQUIRE(claims.can_wait(graph.map_id, graph.nodes.at(stop).id, wanted.robot));
    }

    auto compare() {
        const auto& order = memory.view().orders.at(leader->robot);
        return FollowingOrder{order,*leader,motion,fleet,waiting}.compare(review,
            {graph,window,wanted,detour,links,tick,cap,safe,false},grant);
    }
};
}

TEST_CASE("B29 keeps all four checked exits after the first base", "[following-order][decision-replay]") {
    Crossing s;
    auto& order = s.memory.view().orders.at(s.leader->robot);
    Mission self; self.steps.resize(2);
    REQUIRE_FALSE(s.memory.view().allows(self,1,s.wanted,{}));
    REQUIRE(s.memory.view().allows(self,1,s.wanted,{},&order));
    const auto original = s.held;
    auto result = s.compare();
    REQUIRE(result);
    CHECK(result->queued.finish == 125171);
    CHECK(result->queued.wait == 134740);
    CHECK(result->following.finish == 113700);
    CHECK(result->following.wait == 125127);
    CHECK(result->detour.finish == 88909);
    CHECK(result->detour.wait == 62383);
    CHECK(result->best == Best::Detour);
    CHECK(result->choice.action == Action::Detour);
    CHECK_FALSE(s.review.deadline(s.wanted));
    CHECK(s.held == original);
    CHECK(s.memory.view().in_group(s.wanted));
    // Прямые встречные содержат только №6. №2 ещё далеко, но её выезд уже учтён.
    REQUIRE(s.waiting.size() == 3);
    const auto deadline = s.review.group_deadline(
        {s.graph,s.window,s.wanted,s.detour,s.links,s.tick,{},true,false},*s.leader);
    REQUIRE(deadline);
    const auto subset = group_detour(s.window,s.waiting.back(),s.detour,s.grant,*s.leader,s.motion,
        std::span(s.waiting).first(1),s.tick,[](auto){return true;},nullptr,nullptr,deadline);
    REQUIRE(subset);
    CHECK(subset->direct.beats(subset->detour));
    CHECK(subset->direct.finish == 64034);
    CHECK(subset->detour.finish == 73461);
}

TEST_CASE("B29 the detour leaves the first two edges to the next robot after State",
          "[following-order][decision-replay]") {
    Crossing s;
    const auto& group = s.row.at("transitions");
    REQUIRE(group.size() == 2);
    auto exit = s.waiting.front().path;
    exit.edges.resize(exit.reached + 2);
    exit.nodes.resize(exit.edges.size() + 1);
    REQUIRE(s.graph.nodes.at(exit.nodes.back()).id == "n018");
    for (const auto& step : group) {
        const auto fleet = step.at("occupants").get<std::vector<TrafficOccupant>>();
        const auto held = step.at("held").get<std::vector<ProtectedRoute>>();
        const auto& owner = *std::ranges::find(held,s.leader->robot,&ProtectedRoute::robot);
        const auto& other = *std::ranges::find(held,s.wanted.robot,&ProtectedRoute::robot);
        const auto permit = step.at("window") == 2;
        REQUIRE(s.graph.nodes.at(owner.nodes.at(owner.reached)).id == (permit ? "n044" : "n006"));
        REQUIRE(s.graph.nodes.at(other.nodes.back()).id == "n069");
        REQUIRE(s.graph.nodes.at(other.nodes.at(other.reached)).id == "n040");
        CHECK(FixedRouteGate{}.check(s.graph,fleet,held,exit).granted == permit);
        CHECK_FALSE(FixedRouteGate{}.check(s.graph,fleet,held,s.waiting.front().path).granted);
    }
}

TEST_CASE("Only a complete and current departure order can defer the detour",
          "[following-order][following-group]") {
    Crossing s;
    SECTION("missing distant member") { s.waiting.erase(s.waiting.begin() + 1); }
    SECTION("another robot's base arrived") { ++s.waiting[1].path.reached; }
    SECTION("new attempt") { s.waiting[0].path.key += "-retry"; }
    SECTION("new map") { ++s.waiting[0].path.version; }
    SECTION("different checked edge") { ++s.waiting[1].path.edges[s.waiting[1].path.reached]; }
    SECTION("another update of the same order") { ++s.motion.moving_order->revision; }
    SECTION("different revision in State") { ++s.links[0].revision; }
    SECTION("leader paused") { s.links[0].state = FollowingQueue::State::Paused; }
    SECTION("stale leader") { s.motion.fresh = false; }
    SECTION("leader has not accepted the full departure") { --s.motion.confirmed_exit_edges; }
    SECTION("no room to wait") { s.safe = false; }
    SECTION("no usable detour") { s.grant = 0; }
    SECTION("missing dimensions") {
        auto p = std::ranges::find(s.fleet, s.waiting[1].path.robot, &TrafficOccupant::robot);
        REQUIRE(p != s.fleet.end());
        p->radius.reset();
    }
    SECTION("expired previous deadline") { s.cap = s.tick; }
    REQUIRE_FALSE(s.compare());
    CHECK_FALSE(s.review.deadline(s.wanted));
}

TEST_CASE("A more expensive detour can wait, never issue a different departure",
          "[following-order][following-group]") {
    Crossing s;
    // Меняем только стоимость дальнего ребра. Геометрия и резервы взяты из B29.
    s.graph.edges.at(s.detour.edges.at(6)).cost += 70.;
    const auto original = s.held;
    auto expected = Best::Following;
    SECTION("direct passage after leader is cheaper") {}
    SECTION("do not skip an earlier senior peer") {
        ++s.waiting[1].credit->passed;
        expected = Best::Queued;
    }
    SECTION("do not skip a higher priority") {
        ++s.waiting[0].credit->priority;
        expected = Best::Queued;
    }
    SECTION("earlier deadline wins") { s.cap = s.tick + 1500ms; }
    const auto end = s.cap.value_or(s.tick + 10s);
    const auto first = s.compare();
    REQUIRE(first);
    CHECK(first->best == expected);
    REQUIRE(first->choice.action == Action::Wait);
    CHECK(first->choice.until == end);
    CHECK(s.review.deadline(s.wanted) == end);
    s.tick += 500ms;
    s.cap.reset();
    auto again = s.compare();
    REQUIRE(again);
    CHECK(again->choice.until == end);
    s.links.front().state = FollowingQueue::State::Paused;
    CHECK_FALSE(s.compare());
    s.links.front().state = FollowingQueue::State::Moving;
    s.tick = end;
    CHECK_FALSE(s.compare());
    CHECK(s.held == original);
    REQUIRE(s.memory.view().in_group(s.wanted));
    const auto& seq = s.memory.view().orders.at(s.leader->robot).sequence;
    REQUIRE(seq.size() == 4);
    for (std::size_t i = 0; i < s.waiting.size(); ++i)
        CHECK(seq[i + 1].matches(s.waiting[i].path));
}

TEST_CASE("Reviewing one departure does not disable a separate protection",
          "[following-order][passage-order]") {
    Crossing s;
    auto guard = s.memory.view();
    const auto& own = guard.orders.at(s.leader->robot);
    Mission job;
    job.steps.resize(2);
    REQUIRE(guard.allows(job, 1, s.wanted, {}, &own));
    SECTION("another issued order") {
        auto orders = guard.orders;
        orders.emplace("second", own);
        const BranchGuard other{guard.turns, orders, guard.epoch};
        CHECK_FALSE(other.allows(job, 1, s.wanted, {}, &orders.at(s.leader->robot)));
    }
    SECTION("an active turn") {
        std::map<std::string,GroupTurn> active;
        auto& turn = active["wait"];
        turn.epoch = guard.epoch;
        turn.route = s.wanted;
        const BranchGuard other{active, guard.orders, guard.epoch};
        CHECK_FALSE(other.allows(job, 1, s.wanted, {}, &own));
    }
    SECTION("a service mission") {
        job.transit_yield.emplace();
        CHECK_FALSE(guard.allows(job, 1, s.wanted, {}, &own));
    }
}
