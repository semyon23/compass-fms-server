#include "missions/PassageOrder.hpp"
#include "missions/BranchGuard.hpp"
#include "missions/following/FollowingReview.hpp"
#include "missions/QueueWait.hpp"
#include "traffic/QueueRoute.hpp"
#include "unit_tests/ReplayScene.hpp"

#include <filesystem>
#include <fstream>

namespace {
using namespace traffic;
using namespace std::chrono;
using json = nlohmann::json;
using Link = FollowingQueue::Link;
using Tick = FollowingReview::Tick;

const json& stand() {
    static const auto data = json::parse(std::ifstream(
        std::filesystem::path(__FILE__).parent_path() / "fixtures/queue_wait_stand.json"));
    return data;
}

Link read_link(const json& row) {
    const auto& l = row.at("link");
    const auto state = l.at("state");
    REQUIRE((state == "moving" || state == "out_of_sync" || state == "paused"));
    return {l.at("robot"),l.at("target"),
        state == "moving" ? FollowingQueue::State::Moving :
        state == "paused" ? FollowingQueue::State::Paused : FollowingQueue::State::OutOfSync,
        l.at("direction") == "other" ? FollowingQueue::Direction::Other : FollowingQueue::Direction::Unknown,
        l.at("recheck_at"),l.at("occupied"),l.at("progress"),l.at("key"),l.at("free_edges"),
        l.at("revision"),l.at("has_exit"),l.at("adjacent_update"),l.at("arriving"),l.value("final_update",false)};
}

// Один экземпляр на пару кадров. Номера рёбер берём из исходной тестовой карты.
struct Episode {
    const json& data;
    Graph graph;
    DepartureOrder order;
    ProtectedRoute wanted, leader;
    routing::Route via;
    std::vector<ProtectedRoute> held, waiting;
    std::vector<TrafficOccupant> fleet;
    std::uint32_t revision;
    Link first, last;
    Tick start{seconds(1)}, now, until;
    DetourObservation motion;
    FollowingReview review;

    explicit Episode(const json& sample)
        : data(sample), graph(replay::read_map(stand().at("maps").at(data.at("map").get<std::string>()))),
          revision(data.at("revision")), first(read_link(data.at("first"))), last(read_link(data.at("last"))),
          now(start + milliseconds(data.at("last").at("offset").get<Time>())) {
        order.map = graph.map_id;
        order.version = graph.version;
        order.checked_exits = true;
        order.revision = first.revision;
        for (const auto& m : data.at("sequence"))
            order.sequence.push_back({m.at("robot"),m.at("key"),m.at("anchor"),m.at("edges")});
        data.at("wanted").get_to(wanted);
        data.at("via").at("nodes").get_to(via.nodes);
        data.at("via").at("edges").get_to(via.edges);
        data.at("via").at("seconds").get_to(via.seconds);
        data.at("held").get_to(held);
        data.at("waiting").get_to(waiting);
        data.at("fleet").get_to(fleet);
        const auto& initial = data.at("first");
        initial.at("leader").get_to(leader);
        motion = read_motion(initial);
        const auto choice = compare();
        REQUIRE(choice);
        REQUIRE(choice->action == QueueRoute::Action::Wait);
        REQUIRE(choice->wait->group.finish == data.at("early").get<Time>());
        REQUIRE(choice->detour.group.finish == data.at("bypass").get<Time>());
        until = review.limit_wait(wanted, start + milliseconds(choice->budget));
        REQUIRE(until == start + milliseconds(data.at("wait_ms").get<Time>()));
        const auto& final = data.at("last");
        final.at("leader").get_to(leader);
        motion = read_motion(final);
        *std::ranges::find(held,leader.robot,&ProtectedRoute::robot) = leader;
        std::erase_if(waiting,[&](const auto& p) { return age(p.robot) > DetourTiming::state_interval; });
    }

    Time age(const std::string& robot) const { return data.at("last").at("ages").at(robot).get<Time>(); }

    DetourObservation read_motion(const json& row) const {
        return replay::read_motion({{"observations",{{leader.robot,row.at("motion")}}}},leader);
    }

    std::optional<QueueRoute::Decision> compare() const {
        const GrantWindow window{graph,1.};
        const QueueRoute queue{graph,window,fleet,held,order,motion,waiting};
        return queue.compare(wanted,via,first.free_edges,[](auto offset) { return offset == 0; });
    }
};
}

TEST_CASE("A checked queue wait survives missing samples at both stops", "[queue-wait][queue-route]") {
    for (const auto& row : stand().at("samples")) {
        DYNAMIC_SECTION(row.at("dir").get<std::string>()) {
            Episode e(row);
            const auto reason = row.at("reason");
            const auto next = e.compare();
            // Новый прогноз в этих кадрах невозможен либо срок прошёл.
            REQUIRE_FALSE((next && next->action == QueueRoute::Action::Wait && e.now < e.until));
            QueueWait pending({e.wanted,e.via,e.order,e.first,e.revision});
            const auto retry = [&](Tick now) {
                return pending.resume({e.wanted,e.via,e.order,e.last,e.revision},e.leader,e.motion,now,e.until,
                    [&](const auto& member) { return e.age(member.robot); });
            };
            const auto hold = retry(e.now);
            CHECK(hold.has_value() == (reason != "paused" && reason != "expired"));
            if (reason == "paused" || reason == "expired") continue;
            REQUIRE(hold);
            CHECK(hold->until <= e.until);
            CHECK(hold->until > e.start + milliseconds(row.at("before").get<Time>()));
            if (reason == "forecast") {
                CHECK(hold->reason == QueueWait::Reason::Forecast);
                CHECK(hold->until == e.until);
            } else {
                CHECK(hold->reason == (reason == "state" ? QueueWait::Reason::MemberState : QueueWait::Reason::Release));
                CHECK(hold->until <= e.now + milliseconds(DetourTiming::max_state_review));
            }
            REQUIRE(retry(e.now+milliseconds(1)));
            CHECK(retry(e.now+milliseconds(1))->until <= hold->until);
            CHECK_FALSE(retry(hold->until));
            CHECK_FALSE(retry(e.until));
        }
    }
}

TEST_CASE("Rechecking a queue never creates a new right of way", "[queue-wait][queue-route]") {
    Episode e(stand().at("samples").front());
    QueueWait pending({e.wanted,e.via,e.order,e.first,e.revision});
    const auto check = [&]() {
        return pending.resume({e.wanted,e.via,e.order,e.last,e.revision},e.leader,e.motion,e.now,e.until,
            [&](const auto& member) -> std::optional<Time> { return e.age(member.robot); });
    };
    SECTION("Owner changes"){ e.leader.key += "-next"; }
    SECTION("Other command"){ ++e.last.revision; }
    SECTION("New base for the waiting robot"){ ++e.revision; }
    SECTION("Another boundary"){ ++e.wanted.reached; }
    SECTION("Another detour"){ ++e.via.edges.front(); }
    SECTION("Another direct path"){ ++e.wanted.edges.back(); }
    SECTION("Another conflict"){ e.last.target = "elsewhere"; }
    SECTION("New session"){ ++e.order.epoch; }
    SECTION("New map"){ ++e.wanted.version; }
    SECTION("Leader has left"){ e.leader.reached = e.leader.edges.size(); }
    SECTION("Queue order changed"){ std::swap(e.order.sequence[1], e.order.sequence[2]); }
    SECTION("Exit no longer confirmed"){ --e.motion.confirmed_exit_edges; }
    SECTION("Stopped"){ e.last.state = FollowingQueue::State::Stopped; }
    SECTION("No communication"){ e.last.state = FollowingQueue::State::Unknown; }
    SECTION("Safety stop"){ e.last.state = FollowingQueue::State::FieldStop; }
    SECTION("Fault"){ e.last.state = FollowingQueue::State::Fault; }
    SECTION("Updated forecast lets the normal comparison decide"){ e.motion.fresh=true; }
    SECTION("Earlier deadline"){ e.until=e.now; }
    CHECK_FALSE(check());
}

TEST_CASE("A release needs the same final State, an outstanding reservation and a bounded sync",
          "[queue-wait][queue-route]") {
    Episode e(stand().at("samples").at(3));
    QueueWait pending({e.wanted,e.via,e.order,e.first,e.revision});
    const auto check = [&]() {
        return pending.resume({e.wanted,e.via,e.order,e.last,e.revision},e.leader,e.motion,e.now,e.until,{});
    };
    SECTION("Ordinary disagreement"){ e.last.final_update=false; }
    SECTION("Wrong update"){ ++e.last.revision; }
    SECTION("Unfinished base"){ --e.leader.reached; }
    SECTION("Unrelated stop"){ e.last.state=FollowingQueue::State::Paused; }
    SECTION("Earlier limit takes precedence"){
        e.until=e.now+milliseconds(113);
        const auto hold=check();
        REQUIRE(hold);
        CHECK(hold->until==e.until);
        e.now=e.until;
    }
    CHECK_FALSE(check());
}

TEST_CASE("Only the issued suffix can coexist with release sync", "[queue-wait][queue-route]") {
    Episode e(stand().at("samples").at(3));
    const std::map<std::string,GroupTurn> turns;
    auto next = e.order.following();
    REQUIRE(next);
    next->revision = 1;
    std::map<std::string,DepartureOrder> orders{{e.first.robot,e.order},{next->sequence.front().robot,*next}};
    const BranchGuard guard{turns,orders,e.order.epoch};
    auto& second = orders.at(next->sequence.front().robot);
    auto* original = &orders.at(e.first.robot);
    CHECK(guard.in_group(e.wanted,original));
    CHECK_FALSE(guard.in_group(e.wanted,original,BranchGuard::Review::Release));
    SECTION("Updated route"){ ++second.sequence[0].edges[0]; }
    SECTION("Reordered group"){ std::swap(second.sequence[1],second.sequence[2]); }
    SECTION("Unconfirmed command"){ second.revision=0; }
    SECTION("Exit not checked"){ second.checked_exits=false; }
    CHECK(guard.in_group(e.wanted,original,BranchGuard::Review::Release));
}

namespace {
// Кадры малого стенда используют ту же карту, границу и проверенные выезды,
// что и первый пример. Позиции, резервы, показания и сроки берём из заезда.
struct Handoff {
    const json& frames = stand().at("handoff");
    Episode e{stand().at("samples").front()};
    GrantWindow window{e.graph,1.};
    std::vector<ProtectedRoute> waiting=stand().at("samples").front().at("waiting").get<std::vector<ProtectedRoute>>();
    Link link;
    Tick now;
    const json* frame{};

    void load(const char* pass) {
        frame = &frames.at(pass);
        now = e.start + milliseconds(frame->at("offset").get<Time>());
        link = read_link(*frame);
        frame->at("held").get_to(e.held);
        if (frame->contains("fleet")) frame->at("fleet").get_to(e.fleet);
        const auto base = std::ranges::find(e.held,link.robot,&ProtectedRoute::robot);
        REQUIRE(base != e.held.end());
        e.leader = *base;
        e.motion = e.read_motion(*frame);
        std::erase_if(waiting,[&](const auto& path) { return !frame->at("ages").contains(path.robot); });
    }

    QueueWait::Request request() const { return {e.wanted,e.via,e.order,link,e.revision,e.held}; }
    QueueRoute scene() const { return {e.graph,window,e.fleet,e.held,e.order,e.motion,waiting}; }
    bool stop(std::size_t offset) const {
        return !frame->contains("stops") ||
            frame->at("stops").at(std::to_string(e.wanted.nodes[offset])).get<bool>();
    }
    auto compare() const {
        return scene().compare(e.wanted,e.via,link.free_edges,[&](auto n) { return stop(n); });
    }
    auto age() const {
        return [this](const auto& peer) { return frame->at("ages").at(peer.robot).template get<Time>(); };
    }
};
}

namespace {
using Origin = QueueWait::Review::Source;

// Воспроизводим переход через реальные выдачи и снятие резерва в PassageOrder.
QueueWait transfer(Handoff& h) {
    auto& e = h.e;
    PassageOrder orders;
    orders.begin(e.order.epoch, [](const auto&) { return true; });
    h.load("340");
    REQUIRE(orders.issued(e.order, e.leader, h.link.revision));
    const auto first = h.compare();
    REQUIRE(first);
    REQUIRE(first->action == QueueRoute::Action::Wait);
    REQUIRE(e.until == h.now + milliseconds(first->budget));

    h.load("434");
    const auto checked = h.compare();
    REQUIRE(checked);
    REQUIRE(checked->action == QueueRoute::Action::Wait);
    CHECK(e.review.limit_wait(e.wanted,h.now + milliseconds(checked->budget)) == e.until);
    CHECK(e.until == h.now + 13655ms);
    QueueWait saved(h.request());
    const auto next = e.order.following();
    REQUIRE(next);
    h.load("466");
    const auto base = std::ranges::find(e.held,next->sequence.front().robot,&ProtectedRoute::robot);
    REQUIRE(base != e.held.end());
    REQUIRE(orders.issued(*next,*base,1));
    const auto release = saved.resume(h.request(),e.leader,e.motion,h.now,e.until,h.age());
    REQUIRE(release);
    CHECK(release->reason == QueueWait::Reason::Release);
    CHECK(release->until == h.now + 1s);
    const auto guard = orders.view();
    CHECK(guard.in_group(e.wanted,&guard.orders.at(base->robot)));

    h.load("470");
    PassageOrder::Bases held;
    for (const auto& path : e.held) held.emplace(path.robot,path);
    orders.sync(held);
    REQUIRE(guard.orders.size() == 1);
    const auto& issued = guard.orders.at(e.leader.robot);
    CHECK_FALSE(guard.in_group(e.wanted,&issued));
    REQUIRE(issued.follows(e.order));
    e.order = issued;
    return saved;
}
}

TEST_CASE("The issued successor keeps the same queue on the recorded lane",
          "[queue-wait][queue-route][queue-handoff]") {
    Handoff h;
    auto saved = transfer(h);
    auto& e = h.e;
    REQUIRE(h.frame->at("opposing").empty());
    const auto review = saved.review(h.request(),e.leader);
    REQUIRE(review.source == Origin::Successor);
    CHECK(review.released_key == "lane-2/0/s1");
    CHECK(h.link.key == "lane-6/0/s1");
    CHECK(h.link.free_edges == 1);
    CHECK(h.window.is_junction(e.wanted.nodes[1]));
    const auto stop = [&](auto n) { return h.stop(n); };
    // Из такого же снимка без уже выбранного ожидания новую очередь не создаём.
    CHECK_FALSE(QueueWait::Review{}.compare(h.request(),h.scene(),{},stop));
    const auto choice = review.compare(h.request(),h.scene(),{},stop);
    REQUIRE(choice);
    REQUIRE(choice->wait);
    CHECK(choice->action == QueueRoute::Action::Wait);
    CHECK(choice->advance == 0);
    CHECK_FALSE(choice->approach);
    CHECK(choice->wait->group.finish == 64436);
    CHECK(choice->wait->delay == 15892);
    CHECK(choice->detour.group.finish == 80799);

    // Таймер проверки выезда №2 закончился. Срок всей очереди не меняется.
    const auto until = e.review.limit_wait(e.wanted,h.now + milliseconds(choice->budget));
    CHECK(until == e.until);
    CHECK(until == h.now + 7919ms);
    const auto unchanged = review.compare(h.request(),h.scene(),{},stop,7919);
    REQUIRE(unchanged);
    CHECK(unchanged->action == QueueRoute::Action::Wait);
    CHECK(unchanged->kept);
    CHECK(unchanged->available == 7919);
    const auto expired = review.compare(h.request(),h.scene(),{},stop,0);
    REQUIRE(expired);
    CHECK(expired->action == QueueRoute::Action::Detour);
    CHECK_FALSE(expired->kept);
    const auto old_left = milliseconds(h.frame->at("limit").get<Time>());
    REQUIRE(old_left == 4334ms);
    DetourWait old{e.wanted.key,"amr-06",review.released_key,9,h.now + old_left};
    old.confirmed_exit = true;
    CHECK(review.supersedes(old));
    saved = QueueWait(h.request(),review.released_key);
    const auto same = saved.review(h.request(),e.leader);
    REQUIRE(same.source == Origin::Current);
    CHECK(same.supersedes(old));
    REQUIRE(same.compare(h.request(),h.scene(),{},stop));
    old.blocker_key = h.link.key;
    CHECK_FALSE(same.supersedes(old));
    old.blocker_key = review.released_key;
    old.review.emplace();
    CHECK_FALSE(same.supersedes(old));
    CHECK_FALSE(saved.resume(h.request(),e.leader,e.motion,h.now,until,h.age()));
    e.motion.fresh = false;
    const auto hold = saved.resume(h.request(),e.leader,e.motion,h.now + 5s,until,h.age());
    REQUIRE(hold);
    CHECK(hold->until == until);
    CHECK_FALSE(saved.resume(h.request(),e.leader,e.motion,until,until,h.age()));
    CHECK(e.review.expired(e.wanted,until));
}

TEST_CASE("A different command or an occupied exit cannot inherit a queue",
          "[queue-wait][queue-route][queue-handoff]") {
    Handoff h;
    auto saved = transfer(h);
    auto& e = h.e;
    SECTION("Previous reservation still active") {
        const auto& old = h.frames.at("466").at("held").back();
        REQUIRE(old.at("key") == "lane-2/0/s1");
        e.held.push_back(old.get<ProtectedRoute>());
    }
    SECTION("Previous command is now unrelated") { ++e.revision; }
    SECTION("Dispatch has restarted") { ++e.order.epoch; }
    SECTION("Another map version") { ++e.order.version; }
    SECTION("Different detour") { ++e.via.edges[1]; }
    SECTION("Another route for a waiting robot") { ++e.order.sequence.back().edges.back(); }
    SECTION("The next two robots changed places") { std::swap(e.order.sequence[1],e.order.sequence[2]); }
    SECTION("Exit was not checked") { e.order.checked_exits = false; }
    SECTION("No active reservation") { e.held.pop_back(); }
    SECTION("No accepted command") { e.order.revision = 0; }
    SECTION("A new revision is awaiting confirmation") { ++e.order.revision; }
    SECTION("Leader paused") { h.link.state = FollowingQueue::State::Paused; }
    SECTION("Leader stopped") { h.link.state = FollowingQueue::State::Stopped; }
    SECTION("Missing exit") { h.link.has_exit = false; }
    SECTION("Health fault") { h.link.state = FollowingQueue::State::Fault; }
    SECTION("The first shared node is still uncertain") { h.link.progress = "other"; }
    const auto review = saved.review(h.request(),e.leader);
    CHECK(review.source == Origin::New);
    CHECK_FALSE(review.compare(h.request(),h.scene(),{},[](auto) { return true; }));
    e.motion.fresh = false;
    CHECK_FALSE(saved.resume(h.request(),e.leader,e.motion,h.now,e.until,h.age()));
}

TEST_CASE("A new leader needs fresh data to re-evaluate the stop",
          "[queue-wait][queue-route][queue-handoff]") {
    Handoff h;
    auto pending = transfer(h);
    auto& e = h.e;
    const auto review = pending.review(h.request(),e.leader);
    REQUIRE(review.source == Origin::Successor);
    const auto compare = [&] {
        return review.compare(h.request(),h.scene(),{},[&](auto n) { return h.stop(n); });
    };
    SECTION("A stopped member is no longer available") {
        h.waiting.pop_back();
        CHECK_FALSE(compare());
    }
    SECTION("Unconfirmed movement cannot buy time") {
        e.motion.moving_order.reset();
        CHECK_FALSE(compare());
        CHECK_FALSE(pending.resume(h.request(),e.leader,e.motion,h.now,e.until,h.age()));
    }
    SECTION("The speed estimate expired, but the exit is confirmed") {
        e.motion.fresh = false;
        CHECK_FALSE(compare());
        const auto hold = pending.resume(h.request(),e.leader,e.motion,h.now,e.until,h.age());
        REQUIRE(hold);
        CHECK(hold->reason == QueueWait::Reason::Forecast);
        CHECK(hold->until == e.until);
    }
    SECTION("An earlier deadline remains binding") {
        const auto earlier = e.review.limit_wait(e.wanted,h.now + 1s);
        REQUIRE(earlier == h.now + 1s);
        e.motion.fresh = false;
        CHECK_FALSE(pending.resume(h.request(),e.leader,e.motion,earlier,earlier,h.age()));
    }
}
