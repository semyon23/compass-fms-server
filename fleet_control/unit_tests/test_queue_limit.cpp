#include "missions/QueueWait.hpp"
#include "missions/following/FollowingReview.hpp"
#include "unit_tests/FollowingScene.hpp"
#include "unit_tests/QueueReplay.hpp"
#include "unit_tests/QueueScene.hpp"

namespace {
using namespace queue_test;
using Group = std::optional<following_test::Passage>;
using Action = QueueRoute::Action;

const json& b35() {
    static const auto data = json::parse(std::ifstream(fixtures / "queue_limit_b35.json"));
    return data;
}

FollowingQueue::Link head(const json& row) {
    const auto& link = row.at("link");
    return {.robot=link.at("robot"), .target=link.at("target"), .state=FollowingQueue::State::Moving,
            .direction=FollowingQueue::Direction::Other, .occupied=link.at("occupied"),
            .progress=link.at("progress"), .key=link.at("key"), .free_edges=link.at("free_edges"),
            .revision=link.at("revision"), .has_exit=link.at("has_exit")};
}

const ProtectedRoute& base_of(const Frame& f, const std::string& robot) {
    const auto it = std::ranges::find(f.held, robot, &ProtectedRoute::robot);
    REQUIRE(it != f.held.end());
    return *it;
}
}

TEST_CASE("B35 a future opposing step limits the detour without cancelling the queue",
          "[queue-limit][queue-route][decision-replay]") {
    const auto& rows = b35().at("samples");
    const auto& row = rows.at(1);
    Frame before(0,b35()), f(1,b35());
    REQUIRE(rows.at(0).at("decision").at("action") == "wait");
    REQUIRE_FALSE(rows.at(0).contains("group_stop"));
    REQUIRE(f.graph.nodes.at(f.wanted.nodes.at(f.wanted.reached)).id == "n069");
    REQUIRE(f.free == 0);
    REQUIRE(f.can_hold(0));
    const auto& ready = row.at("ready_opposing");
    REQUIRE(ready.at(0).at("queued").get<bool>());
    REQUIRE(ready.at(1).at("path").get<std::vector<std::uint32_t>>() == f.via.nodes);
    REQUIRE_FALSE(ready.at(1).at("queued").get<bool>());
    const auto& cap = row.at("group_stop");
    Group group{{.first=cap.at("first"), .edge_limit=cap.at("edge_limit"), .lead_robot=cap.at("lead_robot")}};
    REQUIRE_FALSE(cap.at("clearance").get<bool>());
    REQUIRE(group->edge_limit == 8);
    // В журнале 638 встречные рёбра принадлежат только будущему шагу №10.
    for (const auto& peer : b35().at("future")) {
        const auto i = peer.at("edge_index").get<std::size_t>();
        REQUIRE(peer.at("future").get<bool>());
        const auto& base = base_of(f,peer.at("robot"));
        REQUIRE(base.key == peer.at("mission").get<std::string>() + "/0/s0");
        REQUIRE(peer.at("step") == 1);
        CHECK(i > group->edge_limit);
        CHECK(f.graph.nodes.at(f.via.nodes.at(i)).id == peer.at("to").get<std::string>());
        CHECK(f.graph.nodes.at(f.via.nodes.at(i+1)).id == peer.at("from").get<std::string>());
    }
    REQUIRE(FollowingReview::allows_queue_review(group,0));
    const auto old = head(rows.at(0)), link = head(row);
    const QueueWait saved({before.wanted,before.via,before.order,old,rows.at(0).at("revision"),before.held});
    const QueueWait::Request request{f.wanted,f.via,f.order,link,row.at("revision"),f.held,f.fleet};
    const auto& owner = base_of(f,link.robot);
    REQUIRE(request.moving(owner));
    const auto review = saved.review(request,owner);
    REQUIRE(review.source == QueueWait::Review::Source::Current);
    const auto left = rows.at(0).at("decision").at("left_ms").get<Time>() -
        (row.at("at_ms").get<Time>() - rows.at(0).at("at_ms").get<Time>());
    REQUIRE(left == 18123);
    const GrantWindow window{f.graph,1.};
    const QueueRoute scene{f.graph,window,f.fleet,f.held,f.order,f.motion,f.waiting};
    const auto peer = std::ranges::find(f.waiting,f.order.sequence.at(1).key,&ProtectedRoute::key);
    REQUIRE(peer != f.waiting.end());
    const std::array peers{ReadyPassage{*peer}};
    const auto stop = [&](auto n){ return f.can_hold(n); };
    const auto choice = review.compare(request,scene,peers,stop,left);
    REQUIRE(choice);
    REQUIRE(choice->wait);
    CHECK_FALSE(choice->approach);
    CHECK(choice->wait->group.finish == 68177);
    CHECK(choice->detour.group.finish == 76631);
    CHECK(choice->kept);
    CHECK(choice->available == left);
    REQUIRE(row.at("window_edges") == 2);
    REQUIRE(FollowingReview::allows_queue_review(group,row.at("window_edges")));
    CHECK(choice->action == Action::Wait);
    const auto expired = review.compare(request,scene,peers,stop,0);
    REQUIRE(expired);
    CHECK(expired->action == Action::Detour);
    CHECK_FALSE(expired->kept);
    CHECK(group->edge_limit == 8);
}

TEST_CASE("B35 the tenth mission has only a future request until its second step starts",
          "[queue-limit][decision-replay]") {
    const auto& row = b35().at("samples").at(1);
    const auto& turns = b35().at("next");
    const auto& start = turns.at(0);
    Frame f(1,b35());
    const auto path = start.at("path").get<ProtectedRoute>();
    const auto& previous = base_of(f,path.robot);
    REQUIRE(previous.edges.empty());
    REQUIRE(f.graph.nodes.at(previous.nodes.back()).id == "n061");
    REQUIRE(previous.key != path.key);
    REQUIRE(start.at("pass") == 640);
    CHECK(start.at("at_ms").get<Time>() - row.at("at_ms").get<Time>() == 131);
    // Проверяем новый шаг отдельно. Его маршрут не участвует в расчёте прохода 638.
    for (const auto& peer : b35().at("future")) {
        REQUIRE(peer.at("step") == start.at("step"));
        REQUIRE(peer.at("robot").get<std::string>() == path.robot);
        const auto i = peer.at("edge_index").get<std::size_t>();
        const std::array reverse{f.via.nodes.at(i+1),f.via.nodes.at(i)};
        CHECK(std::ranges::search(path.nodes,reverse).begin() != path.nodes.end());
    }
    CHECK(start.at("window_edges") == 0);
    REQUIRE(turns.at(1).at("window_edges") == 2);
    const auto base = turns.at(2).at("base").get<ProtectedRoute>();
    REQUIRE(base.key == path.key);
    REQUIRE(base.edges.size() == 2);
    CHECK(std::ranges::equal(base.edges,std::span(path.edges).first(2)));
    CHECK(f.graph.nodes.at(base.nodes.back()).id == "n082");
}

TEST_CASE("B35 the third route changes only after the first detour is actually released",
          "[queue-limit][queue-route][horizon-wait][decision-replay]") {
    for (auto index : {2,3}) {
        const auto& row = b35().at("samples").at(index);
        CAPTURE(row.at("pass"));
        Frame f(index,b35());
        const auto& here = base_of(f,f.wanted.robot);
        REQUIRE(f.graph.nodes.at(here.nodes.back()).id == "n071");
        REQUIRE_FALSE(f.can_hold(0));
        const GrantWindow window{f.graph,1.};
        GateResult gate;
        gate.detour = f.via;
        const bool current_stop = replay::horizon_wait(f.graph,window,f.fleet,f.held,here,row,gate);
        REQUIRE(current_stop);
        const auto left = row.at("decision").at("available_ms").get<Time>();
        const QueueRoute scene{f.graph,window,f.fleet,f.held,f.order,f.motion,f.waiting};
        const auto choice = scene.compare(f.wanted,f.via,f.free,
            [&](auto n){ return n == 0 ? current_stop : f.can_hold(n); }, {left,true});
        REQUIRE(choice);
        REQUIRE(choice->wait);
        const auto& one = f.order.sequence.at(2);
        const auto& base = base_of(f,one.robot);
        if (index == 2) {
            REQUIRE(base.edges.size() == one.anchor);
            CHECK(choice->bypasses.empty());
            CHECK(choice->action == Action::Wait);
            CHECK(choice->wait->extra_delay(choice->detour) == 0);
        } else {
            REQUIRE(base.edges.size() == one.anchor + 2);
            CHECK(choice->bypasses == std::vector<std::string>{one.key});
            CHECK(choice->action == Action::Detour);
            CHECK(choice->wait->extra_delay(choice->detour) == 28700);
        }
    }
}

TEST_CASE("Only a future limit with no active passage can keep a queue offer", "[queue-limit]") {
    auto allowed = [](const Group& group, std::size_t edges) {
        return FollowingReview::allows_queue_review(group,edges);
    };
    CHECK(allowed({},0));
    CHECK(allowed({},2));
    Group cap{{.edge_limit=8}};
    CHECK(allowed(cap,8));
    CHECK_FALSE(allowed(cap,9));
    for (std::size_t edges : {0,2}) {
        CAPTURE(edges);
        auto deny = [&](auto change) {
            auto g = cap;
            change(*g);
            CHECK_FALSE(allowed(g,edges));
        };
        deny([](auto& p){ p.edge_limit=0; });
        deny([](auto& p){ p.contested_edge=9; });
        deny([](auto& p){ p.contested_edge=0; });
        deny([](auto& p){ p.first=true; });
        deny([](auto& p){ p.lead_robot="leader"; });
        deny([](auto& p){ p.shared.set(0); });
        deny([](auto& p){ p.peer=true; });
        deny([](auto& p){ p.joint=true; });
        deny([](auto& p){ p.merge=true; });
        deny([](auto& p){ p.peer_stop=true; });
        deny([](auto& p){ p.order=true; });
        deny([](auto& p){ p.retained_order=true; });
    }
}
