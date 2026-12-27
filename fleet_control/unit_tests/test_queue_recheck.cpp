#include "traffic/QueueRecheck.hpp"
#include "missions/QueueWait.hpp"
#include "missions/following/FollowingReview.hpp"
#include "unit_tests/QueueScene.hpp"
#include "unit_tests/FollowingScene.hpp"

namespace {
using namespace queue_test;
void add_claims(TrafficPassages& claims, const Graph& graph, const ProtectedRoute& path, bool held) {
    for (auto i = path.reached; i < path.nodes.size(); ++i)
        claims.add(graph.map_id, graph.nodes.at(path.nodes.at(i)).id, path.robot,
            held ? TrafficPassages::Part::Retained : TrafficPassages::Part::UnreleasedTail);
}

std::vector<ReadyPassage> candidates(const json& ranks, const std::vector<ProtectedRoute>& paths) {
    std::vector<ReadyPassage> result;
    for (const auto& path : paths) {
        const auto& row = ranks.at(result.size());
        const GrantRank rank{row.at("rank"), row.at("wait_ms")};
        REQUIRE(rank.score == 1 + rank.wait_ms / 30'000);
        result.push_back({path, rank, PassageCredit{1, row.at("passed_robots")}});
    }
    std::ranges::sort(result, std::greater{}, &ReadyPassage::rank);
    return result;
}
}
TEST_CASE("An unranked exit can be checked again after the approach clears", "[queue-recheck]") {
    const auto data = json::parse(std::ifstream(fixtures / "queue_recheck.json"));
    const auto graph = replay::read_map(data.at("map"));
    const GrantWindow window{graph, 1.};
    for (const auto& sample : data.at("samples")) {
        DYNAMIC_SECTION(sample.at("case").get<std::string>()) {
            const auto& f = sample.at("frame");
            REQUIRE(sample.at("group").at("order").empty());
            REQUIRE(sample.at("group").at("members").at(0).at("checked_edges") == 0);
            REQUIRE(sample.at("issued") == json::array({"n069","n051","X"}));
            const auto& link = f.at("following_chain").at(0);
            const auto rev = link.at("revision").get<std::uint32_t>();
            auto fleet = f.at("occupants").get<std::vector<TrafficOccupant>>();
            auto held = f.at("held").get<std::vector<ProtectedRoute>>();
            const auto original = held;
            const auto found = std::ranges::find(held, link.at("robot").get<std::string>(), &ProtectedRoute::robot);
            REQUIRE(found != held.end());
            const auto& head = *found;
            auto motion = replay::read_motion(f, head);
            const auto paths = sample.at("paths").get<std::vector<ProtectedRoute>>();
            const auto& wanted = paths.at(1);
            REQUIRE(wanted == f.at("wanted").get<ProtectedRoute>());
            const auto stopped = candidates(sample.at("ranks"), paths);
            REQUIRE(stopped.front().path == paths.at(0));
            REQUIRE(stopped.back().path == wanted);
            TrafficPassages claims;
            for (const auto& path : held) add_claims(claims, graph, path, true);
            for (const auto& path : paths) add_claims(claims, graph, path, false);
            const auto allowed = [&](const ProtectedRoute& p, std::size_t end) {
                return claims.can_wait(graph.map_id, graph.nodes.at(p.nodes.at(end)).id, p.robot);
            };
            routing::Route via;
            const auto& detour = f.at("gate").at("detour");
            detour.at("edges").get_to(via.edges);
            detour.at("nodes").get_to(via.nodes);
            detour.at("seconds").get_to(via.seconds);
            const QueueRecheck scene{graph, window, fleet, held};
            auto order = scene.predict(head, rev, 17, stopped, allowed);
            REQUIRE(order);
            REQUIRE(order->issued(head));
            REQUIRE(order->sequence.size() == 4);
            REQUIRE(order->epoch == 17);
            const QueueRoute route{graph, window, fleet, held, *order, motion, paths};
            const auto can_hold = [&](std::size_t n) {
                return f.at("can_wait").at(std::to_string(wanted.nodes.at(wanted.reached + n))).get<bool>();
            };
            REQUIRE(order->checked_exits);
            REQUIRE(order->revision == rev);
            REQUIRE(order->sequence.front().robot == head.robot);
            REQUIRE(order->sequence.at(1).robot == paths.front().robot);
            const auto checked = std::ranges::find(order->sequence, wanted.robot, &DepartureOrder::Entry::robot);
            REQUIRE(checked != order->sequence.end());
            REQUIRE(graph.nodes.at(wanted.nodes.at(checked->anchor + checked->edges.size())).id == "n044");
            REQUIRE(f.at("ready_opposing").front().at("queued").get<bool>());
            REQUIRE(link.at("state") == "moving");
            REQUIRE(link.at("direction") == "other");
            FollowingQueue::Link leader{.robot=link.at("robot"), .target=link.at("target"),
                .state=FollowingQueue::State::Moving, .direction=FollowingQueue::Direction::Other,
                .occupied=link.at("occupied"), .progress=link.at("progress"), .key=link.at("key"),
                .free_edges=link.at("free_edges"), .revision=rev, .has_exit=link.at("has_exit")};
            const QueueWait::Request request{wanted, via, *order, leader, f.at("revision"), held, fleet};
            REQUIRE(request.moving(head));
            std::optional<following_test::Passage> cap;
            if (sample.at("case") == "lane3") {
                REQUIRE(f.at("opposing").at(0).at("future").get<bool>());
                const auto& group = f.at("group_stop");
                cap = following_test::Passage{.first=group.at("first"),
                    .edge_limit=group.at("edge_limit"), .lead_robot=group.at("lead_robot")};
                REQUIRE(cap->edge_limit == 4);
                REQUIRE_FALSE(FollowingReview::allows_queue_review(cap, 5));
            } else {
                REQUIRE_FALSE(f.contains("group_stop"));
                REQUIRE(f.at("opposing").empty());
            }
            REQUIRE(FollowingReview::allows_queue_review(cap, 0));
            const QueueWait::Review review{};
            const auto peers = std::span(stopped).first(1);
            const auto choice = review.compare(request, route, peers, can_hold);
            REQUIRE(choice);
            REQUIRE(choice->approach);
            REQUIRE(choice->wait);
            CAPTURE(sample.at("pass"), choice->available, choice->approach->group.finish, choice->wait->group.finish,
                    choice->detour.group.finish, choice->approach->group.wait, choice->wait->group.wait,
                    choice->detour.group.wait, choice->approach->delay, choice->detour.delay,
                    order->sequence.at(2).key, order->sequence.at(3).key);
            REQUIRE(choice->action == QueueRoute::Action::Approach);
            REQUIRE(choice->approach->beats(choice->detour, choice->available));
            REQUIRE(choice->advance == 1);
            const auto gate = FollowingReview::approach(graph, fleet, held, wanted, choice->advance);
            REQUIRE(gate.granted);
            REQUIRE(allowed(wanted, wanted.reached + 1));
            REQUIRE(gate.released_nodes == wanted.reached + 2);
            REQUIRE(graph.nodes.at(wanted.nodes.at(gate.released_nodes - 1)).id == "P");
            REQUIRE(held == original);

            // Остановка у P запрещена. Разрешено только ожидание там, где уже стоим.
            const auto stay = review.compare(request, route, peers, [](auto n) { return !n; });
            REQUIRE(stay);
            REQUIRE_FALSE(stay->approach);
            REQUIRE(stay->action == QueueRoute::Action::Wait);
            // Следующий State лидера меняет остаток пути, но не выданную команду.
            const QueueWait saved(request);
            auto next_held = held;
            auto next_fleet = fleet;
            auto& next = next_held.at(found - held.begin());
            ++next.reached;
            auto next_link = leader;
            next_link.occupied = next_link.progress = graph.nodes.at(next.nodes.at(next.reached)).id;
            const auto body = std::ranges::find(next_fleet, next.robot, &TrafficOccupant::robot);
            REQUIRE(body != next_fleet.end());
            body->node = next_link.occupied;
            body->pose.reset();
            const QueueRecheck again{graph, window, next_fleet, next_held};
            const auto next_order = again.predict(next, rev, 17, stopped, allowed);
            REQUIRE(next_order);
            const QueueWait::Request updated{wanted, via, *next_order, next_link, request.revision,
                                             next_held, next_fleet};
            REQUIRE(updated.moving(next));
            REQUIRE(saved.review(updated, next).source == QueueWait::Review::Source::Current);
            using namespace std::chrono;
            FollowingReview timer;
            const auto now = FollowingReview::Tick{};
            const auto until = timer.limit_wait(wanted, now + milliseconds(stay->available));
            REQUIRE(timer.limit_wait(wanted, until + seconds(1)) == until);
            REQUIRE(timer.expired(wanted, until));
            const auto expired = review.compare(request, route, peers, can_hold, 0);
            REQUIRE(expired);
            REQUIRE(expired->available == 0);
            REQUIRE(expired->action == QueueRoute::Action::Detour);
            const auto short_limit = review.compare(request, route, peers, can_hold, 1);
            REQUIRE(short_limit);
            REQUIRE(short_limit->available == 1);
            REQUIRE_FALSE(review.compare(request, route, {}, can_hold));
            REQUIRE_FALSE(scene.predict(head, rev, 17, stopped, [](const auto&, auto) { return false; }));
            REQUIRE_FALSE(scene.predict(head, rev, 17, std::span(stopped).first(1), allowed));
            REQUIRE_FALSE(scene.predict(head, 0, 17, stopped, allowed));
            auto duplicate = stopped;
            duplicate.back() = duplicate.front();
            REQUIRE_FALSE(scene.predict(head, rev, 17, duplicate, allowed));
            auto changed = head;
            ++changed.version;
            REQUIRE_FALSE(scene.predict(changed, rev, 17, stopped, allowed));
            ++order->revision;
            REQUIRE_FALSE(request.moving(head));
            REQUIRE_FALSE(route.compare(wanted, via, 1, can_hold));
            --order->revision;
            leader.state = FollowingQueue::State::Paused;
            REQUIRE_FALSE(request.moving(head));
            motion.fresh = false;
            REQUIRE_FALSE(route.compare(wanted, via, 1, can_hold));
            motion.fresh = true;
            auto& obstacle = fleet.back();
            obstacle.node = "P";
            obstacle.pose.reset();
            REQUIRE_FALSE(scene.predict(head, rev, 17, stopped, allowed));
            REQUIRE_FALSE(FollowingReview::approach(graph, fleet, held, wanted, 1).granted);
            REQUIRE(held == original);
        }
    }
}

namespace {
struct ArrivalFrame {
    std::vector<ProtectedRoute> held, paths;
    std::vector<TrafficOccupant> fleet;
    std::uint32_t revision;
    FollowingQueue::Link link;
    routing::Route via;
    DetourObservation motion;
    TrafficPassages claims;

    ArrivalFrame(const Graph& graph, const json& f)
        : held(f.at("held")), paths(f.at("paths")), fleet(f.at("occupants")), revision(f.at("revision")) {
        const auto& l = f.at("following_chain").at(0);
        REQUIRE(l.at("state") == "moving");
        REQUIRE(l.at("direction") == "other");
        link = {.robot=l.at("robot"), .target=l.at("target"), .state=FollowingQueue::State::Moving,
            .direction=FollowingQueue::Direction::Other, .occupied=l.at("occupied"), .progress=l.at("progress"),
            .key=l.at("key"), .free_edges=l.at("free_edges"), .revision=l.at("revision"), .has_exit=l.at("has_exit")};
        REQUIRE(f.at("base_request").get<bool>());
        REQUIRE(wanted() == f.at("wanted").get<ProtectedRoute>());
        const auto& route = f.at("gate").at("detour");
        route.at("nodes").get_to(via.nodes);
        route.at("edges").get_to(via.edges);
        route.at("seconds").get_to(via.seconds);
        motion = replay::read_motion(f, owner());
        for (const auto& p : held) add_claims(claims, graph, p, true);
        for (const auto& p : paths) add_claims(claims, graph, p, false);
    }
    const ProtectedRoute& base(const std::string& robot) const {
        const auto pos = std::ranges::find(held, robot, &ProtectedRoute::robot);
        if (pos == held.end()) throw std::runtime_error("Missing base for " + robot);
        return *pos;
    }
    const ProtectedRoute& wanted() const { return paths.at(1); }
    const ProtectedRoute& owner() const { return base(link.robot); }
    QueueWait::Request request(const DepartureOrder& order) const {
        return {wanted(), via, order, link, revision, held, fleet};
    }
};
}

TEST_CASE("A granted approach keeps the remaining wait at the confirmed boundary", "[queue-arrival]") {
    using namespace std::chrono;
    const auto data = json::parse(std::ifstream(fixtures / "queue_arrival.json"));
    const auto graph = replay::read_map(json::parse(std::ifstream(fixtures / "queue_recheck.json")).at("map"));
    const GrantWindow window{graph, 1.};
    for (const auto& s : data) {
        DYNAMIC_SECTION(s.at("name").get<std::string>()) {
            const auto& first = s.at("before");
            const auto& last = s.at("after");
            ArrivalFrame start(graph, first), end(graph, last);
            const auto& wire = s.at("mqtt");
            REQUIRE(wire.at(1).at("released") == json::array({"n069","P"}));
            REQUIRE(wire.at(2).at("node") == "P");
            REQUIRE(wire.at(2).at("request").get<bool>());
            REQUIRE(wire.at(2).at("revision") == end.revision);
            REQUIRE(wire.at(3).at("released") == json::array({"P","n069"}));
            const auto can_stop = [&](const ProtectedRoute& p, std::size_t n) {
                return start.claims.can_wait(graph.map_id, graph.nodes.at(p.nodes.at(n)).id, p.robot);
            };
            const auto stopped = candidates(first.at("ranks"), start.paths);
            const QueueRecheck scene{graph, window, start.fleet, start.held};
            const auto order = scene.predict(start.owner(), start.link.revision, 17, stopped, can_stop);
            REQUIRE(order);
            for (std::size_t i = 0; i < order->sequence.size(); ++i)
                REQUIRE(order->sequence[i].key == s.at("decision").at("sequence").at(i).get<std::string>());
            const QueueRoute route{graph, window, start.fleet, start.held, *order, start.motion, start.paths};
            const auto req = start.request(*order);
            const auto choice = QueueWait::Review{}.compare(req, route, std::span(stopped).first(1),
                [&](auto n) { return can_stop(req.path, req.path.reached + n); });
            REQUIRE(choice);
            REQUIRE(choice->action == QueueRoute::Action::Approach);
            REQUIRE(choice->advance == 1);
            REQUIRE(choice->available == 30'000);
            const auto begin = QueueWait::Tick{milliseconds(first.at("at_ms").get<Time>())};
            const auto now = QueueWait::Tick{milliseconds(last.at("at_ms").get<Time>())};
            const auto until = begin + milliseconds(choice->available);
            REQUIRE(end.owner().reached == start.owner().reached + 1);
            REQUIRE_FALSE(end.motion.fresh);
            REQUIRE_FALSE(end.motion.progress);
            REQUIRE(end.link.free_edges == 0);
            REQUIRE(end.claims.can_wait(graph.map_id, "P", end.wanted().robot));
            REQUIRE_FALSE(window.is_junction(end.wanted().nodes.at(end.wanted().reached)));
            std::optional<following_test::Passage> cap;
            if (s.at("ten").get<bool>()) {
                const auto& group = last.at("group_stop");
                cap = following_test::Passage{.first=group.at("first"), .edge_limit=group.at("edge_limit"),
                    .lead_robot=group.at("lead_robot")};
                REQUIRE_FALSE(FollowingReview::allows_queue_review(cap, 6));
            } else REQUIRE(last.at("group_stop").is_null());
            REQUIRE(FollowingReview::allows_queue_review(cap, last.at("window_edges").get<std::size_t>()));
            FollowingReview bounds;
            const auto propose = [&] {
                return QueueArrival{QueueWait(req), choice->advance, start.owner().reached, until};
            };
            const auto& position = end.base(end.wanted().robot);
            auto issued = position;
            issued.reached = start.wanted().reached;
            REQUIRE_FALSE(propose().accept(start.base(req.path.robot), end.revision, bounds));
            REQUIRE_FALSE(propose().accept(issued, start.revision, bounds));
            auto wrong = issued;
            ++wrong.edges.back();
            REQUIRE_FALSE(propose().accept(wrong, end.revision, bounds));
            REQUIRE_FALSE(bounds.deadline(end.wanted()));

            auto saved = propose().accept(issued, end.revision, bounds);
            REQUIRE(saved);
            const auto deadline = bounds.deadline(end.wanted());
            REQUIRE(deadline == until);
            const auto restore = [&] {
                return saved->arrival_order(end.wanted(), end.via, end.link, end.revision, end.owner(), 17);
            };
            const auto* at = restore();
            REQUIRE(at);
            auto rebased = *at;
            REQUIRE(rebased.issued(end.owner()));
            for (std::size_t i = 0; i < order->sequence.size(); ++i) {
                const auto& member = rebased.sequence[i];
                if (member.robot != req.path.robot) REQUIRE(member == order->sequence[i]);
                else {
                    REQUIRE(member.anchor == position.reached);
                    REQUIRE(member.matches(end.wanted()));
                }
            }
            auto current = end.request(rebased);
            const auto review = saved->review(current, end.owner());
            REQUIRE(review.source == QueueWait::Review::Source::Current);
            const auto age = [&](const DepartureOrder::Entry& member) -> std::optional<Time> {
                const auto path = std::ranges::find(end.paths, member.robot, &ProtectedRoute::robot);
                if (path == end.paths.end() || !member.matches(*path) ||
                    end.base(member.robot).edges.size() != member.anchor) return {};
                return last.at("age").at(member.robot).get<Time>();
            };
            const auto hold = [&](auto tick) {
                return saved->resume(current, end.owner(), end.motion, tick, *deadline, age);
            };
            const auto wait = hold(now);
            REQUIRE(wait);
            REQUIRE(wait->reason == QueueWait::Reason::Forecast);
            CHECK(duration_cast<milliseconds>(wait->until - now).count() ==
                  (s.at("ten").get<bool>() ? 24664 : 24663));
            const auto repeat = hold(now + seconds(1));
            REQUIRE(repeat);
            CHECK(repeat->until == until);
            CHECK_FALSE(hold(until));
            CHECK_FALSE(hold(until + milliseconds(1)));
            CHECK_FALSE(saved->arrival_order(req.path, end.via, end.link, end.revision, end.owner(), 17));
            CHECK_FALSE(saved->arrival_order(end.wanted(), end.via, end.link, start.revision, end.owner(), 17));
            CHECK_FALSE(saved->arrival_order(end.wanted(), end.via, end.link, end.revision, end.owner(), 18));
            const auto snapshot = end.motion;
            const auto peers = candidates(last.at("ranks"), end.paths);
            const auto compare = [&](Time left) {
                const QueueRoute at_stop{graph, window, end.fleet, end.held, rebased, end.motion, end.paths};
                return review.compare(current, at_stop, std::span(peers).first(1),
                    [](auto offset) { return offset == 0; }, left);
            };
            const auto left = duration_cast<milliseconds>(until - now).count();
            REQUIRE_FALSE(compare(left));
            // Отдельная проверка с новым измерением на той же base.
            end.motion.fresh = true;
            end.motion.progress = ForecastProgress{0, 1., 0, end.motion.confirmed_exit_edges};
            CHECK_FALSE(hold(now));
            const auto next = compare(left);
            REQUIRE(next);
            CHECK(next->available <= left);
            CHECK(next->action == QueueRoute::Action::Wait);
            const auto expired = compare(0);
            REQUIRE(expired);
            CHECK(expired->action == QueueRoute::Action::Detour);
            end.motion = snapshot;
            --end.motion.confirmed_exit_edges;
            CHECK_FALSE(hold(now));
            end.motion = snapshot;
            end.motion.moving_order.reset();
            CHECK_FALSE(hold(now));
            end.motion = snapshot;
            for (auto state : {FollowingQueue::State::Paused, FollowingQueue::State::Fault,
                    FollowingQueue::State::FieldStop, FollowingQueue::State::Unknown}) {
                end.link.state = state;
                CHECK_FALSE(hold(now));
            }
            end.link.state = FollowingQueue::State::Moving;
            auto earlier = end.owner();
            earlier.reached = start.owner().reached - 1;
            CHECK_FALSE(saved->arrival_order(end.wanted(), end.via, end.link, end.revision, earlier, 17));
            auto released = end.owner();
            released.reached = released.edges.size();
            CHECK_FALSE(saved->arrival_order(end.wanted(), end.via, end.link, end.revision, released, 17));
            ++end.link.revision;
            CHECK_FALSE(restore());
            --end.link.revision;
            end.link.target = "other";
            CHECK_FALSE(restore());
            end.link.target = start.link.target;
            ++end.via.edges.back();
            CHECK_FALSE(restore());
            --end.via.edges.back();
            ++end.via.nodes[1];
            CHECK_FALSE(restore());
            --end.via.nodes[1];
            CHECK(restore());
            saved->update(current, end.owner(), review, {});
            REQUIRE(restore());
            REQUIRE(hold(now));
            CHECK(bounds.limit_wait(end.wanted(), now + seconds(30)) == until);
            end.paths.front().key += "-changed";
            CHECK_FALSE(hold(now));
        }
    }
}
