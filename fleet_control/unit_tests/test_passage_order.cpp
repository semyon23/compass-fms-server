#include "missions/PassageOrder.hpp"
#include "traffic/DecisionRecord.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>

namespace {

using namespace traffic;
using namespace std::chrono_literals;
using Next = GroupTurn::Next;
using TimePoint = PassageOrder::TimePoint;
constexpr auto running = [](const auto&) { return true; };
constexpr auto available = [] { return false; };

TEST_CASE("Only the reserved exit confirms the order recorded in B18", "[passage-order][decision-replay]") {
    const auto dir = std::filesystem::path(__FILE__).parent_path() / "fixtures";
    const auto frames = nlohmann::json::parse(std::ifstream(dir / "passage_order_b18.json"));
    REQUIRE(frames.size() == 2);
    const auto& frame = frames.at(GENERATE(0u, 1u));
    CAPTURE(frame.at("line"));
    const auto before = frame.at("before").get<ProtectedRoute>();
    auto base = frame.at("reserved").get<ProtectedRoute>();
    const auto revision = frame.at("revision").get<std::uint32_t>();
    // Из журнала берём очередь и выданный выезд лидера.
    // Остальные заявки — намерения. Их границы здесь не выдаём.
    DepartureOrder plan{.map = base.map, .version = base.version, .epoch = 8};
    for (const auto& row : frame.at("requests"))
        plan.sequence.push_back({row.at("robot"), row.at("key"), row.at("anchor"), row.at("edges")});

    PassageOrder queue;
    queue.begin(8, running);
    const auto group = queue.view();
    REQUIRE_FALSE(queue.issued(plan, before, revision));
    auto shorter = base;
    shorter.nodes.pop_back();
    shorter.edges.pop_back();
    CHECK_FALSE(queue.issued(plan, shorter, revision));
    auto different = base;
    ++different.edges.back();
    CHECK_FALSE(queue.issued(plan, different, revision));
    auto stale = plan;
    --stale.epoch;
    CHECK_FALSE(queue.issued(stale, base, revision));
    CHECK(queue.empty());

    REQUIRE(queue.issued(plan, base, revision));
    REQUIRE(group.orders.size() == 1);
    CHECK(group.orders.at(base.robot).revision == revision);
    CHECK(group.in_group(base));
    const auto& next = plan.sequence.at(1);
    ProtectedRoute peer{next.robot, next.key, base.map, base.version};
    CHECK(group.in_group(peer));
    ++peer.version;
    CHECK_FALSE(group.in_group(peer));
    const auto mission = next.key.substr(0, next.key.find('/'));
    CHECK_FALSE(queue.held(mission)); // Подсказка не запрещает независимое движение.

    ++base.reached;
    queue.sync({{base.robot, base}});
    REQUIRE(group.orders.contains(base.robot));
    SECTION("exit cleared") { base.reached = base.edges.size(); }
    SECTION("new step") { base.key += "/other"; }
    SECTION("different map version") { ++base.version; }
    SECTION("new dispatch stream") { queue.begin(9, running); }
    queue.sync({{base.robot, base}});
    CHECK(queue.empty());
}

TEST_CASE("An approach delay cannot cancel a group hold", "[passage-order]") {
    PassageOrder queue;
    queue.begin(8, running);
    queue.postpone("a", PassageOrder::Wait::Approach);
    CHECK(queue.postponed("a"));
    CHECK_FALSE(queue.held("a"));
    queue.postpone("a", PassageOrder::Wait::Group);
    queue.postpone("a", PassageOrder::Wait::Approach);
    CHECK(queue.held("a"));
    CHECK_FALSE(queue.postponed("b"));
    queue.begin(8, running);
    CHECK_FALSE(queue.postponed("a"));
    CHECK_FALSE(queue.held("a"));
}

TEST_CASE("The remaining time belongs to one pair at one boundary", "[passage-order]") {
    PassageOrder queue;
    queue.begin(8, running);
    GroupTurn turn;
    turn.route = {"a", "m1/s0", "map", 1, {0, 1}, {0}};
    turn.until = TimePoint{} + 12s;
    turn.pair.emplace();
    const auto hold = [](const auto&, auto&) { return Next::Hold; };
    const auto retry = [](const auto&, auto&) { return Next::Replan; };
    CHECK_FALSE(queue.consider("m1", {}, hold));
    CHECK_FALSE(queue.consider("m1", turn, retry));
    CHECK_FALSE(queue.consider("m1", turn, [](const auto&, auto&) { return Next::Grant; }));
    CHECK(queue.empty());
    REQUIRE(queue.consider("m1", turn, hold));
    CHECK_FALSE(queue.pair_limit("m1", turn.route, {}));
    queue.resume(retry, [] { return true; }); // Лимит исчерпан до следующей проверки.
    REQUIRE(queue.view().turns.at("m1").active);
    SECTION("owner finished") {
        queue.begin(8, [](const auto&) { return false; });
        CHECK(queue.empty());
        return;
    }
    SECTION("old stream cannot issue a grant") {
        queue.begin(9, running);
        queue.resume([](const auto&, auto&) { FAIL("stale turn"); return Next::Grant; }, available);
        CHECK_FALSE(queue.view().turns.at("m1").active);
        return;
    }
    queue.resume(retry, available);
    ProtectedRoute base{"a", "m1/s0", "map", 1, {0}, {}};
    queue.sync({{base.robot, base}});
    REQUIRE(queue.pair_limit("m1", turn.route, {}) == turn.until);
    DetourReview prior{turn.route.key, "other", 0, TimePoint{} + 5s};
    CHECK(queue.pair_limit("m1", turn.route, prior) == prior.until);
    prior.until = TimePoint{} + 20s;
    CHECK(queue.pair_limit("m1", turn.route, prior) == turn.until);
    prior.until = TimePoint{} + 1s;
    ++prior.reached;
    CHECK(queue.pair_limit("m1", turn.route, prior) == turn.until);
    SECTION("extended base") { base = turn.route; }
    SECTION("different step") { base.key = "m1/s1"; }
    queue.sync({{base.robot, base}});
    CHECK(queue.empty());
    CHECK(queue.pair_limit("m1", turn.route, {}) == TimePoint::max());
}

TEST_CASE("A repeated State cannot release a crossing or restart the timer", "[passage-order]") {
    // A → X ждёт, пока лидер проедет L → X → Y.
    Graph graph;
    graph.map_id = "map";
    graph.version = 1;
    graph.nodes = {{"A", 0, 1}, {"X", 1, 1}, {"L", 1, 0}, {"Y", 1, 2}};
    graph.edges = {{"AX", 0, 1, 1}, {"LX", 2, 1, 1}, {"XY", 1, 3, 1}};
    graph.node_index = {{"A", 0}, {"X", 1}, {"L", 2}, {"Y", 3}};
    std::vector<ProtectedRoute> bases{
        {"a", "m1/s0", "map", 1, {0}, {}}, {"lead", "m2/s0", "map", 1, {2, 1, 3}, {1, 2}}};
    std::vector<TrafficOccupant> fleet{{"a", "map", "A", true, true}, {"lead", "map", "L", false, true}};
    DetourObservation motion;
    motion.moving_order = DetourOrder{1, 1};
    motion.confirmed_exit_edges = 2;
    GroupTurn turn;
    turn.route = {"a", "m1/s0", "map", 1, {0, 1}, {0}};
    turn.leader = "lead";
    turn.key = "m2/s0";
    turn.leave = 2;
    turn.exit_node = 3;
    turn.revision = 1;
    turn.until = TimePoint{} + 9s;

    int attempts = 0;
    bool accepted = false;
    TimePoint now{};
    const auto review = [&](const auto& mission, GroupTurn& saved) {
        CHECK(mission == "m1");
        return saved.advance(graph, fleet, bases, motion, now, [&](const auto& path, const auto&) {
            ++attempts;
            CHECK(path == turn.route);
            return accepted;
        });
    };
    PassageOrder queue;
    queue.begin(8, running);
    REQUIRE(queue.consider("m1", turn, review));
    now += 1s;
    queue.begin(8, running);
    queue.sync({{"a", bases[0]}, {"lead", bases[1]}});
    queue.resume(review, available);
    REQUIRE(queue.view().turns.at("m1").until == turn.until);
    CHECK(attempts == 0);

    bases[1].reached = 2;
    fleet[1].node = "Y";
    SECTION("timeout takes precedence over a new grant") {
        now = turn.until;
        queue.resume(review, available);
        CHECK(attempts == 0);
    }
    SECTION("retry a failed submission only while the original wait is active") {
        queue.resume(review, available);
        CHECK(attempts == 1);
        CHECK(queue.view().turns.at("m1").active);
        CHECK(queue.view().turns.at("m1").until == turn.until);
        accepted = true;
        queue.resume(review, available);
        queue.resume(review, available);
        CHECK(attempts == 2);
    }
    CHECK_FALSE(queue.view().turns.at("m1").active);
}

} // namespace
