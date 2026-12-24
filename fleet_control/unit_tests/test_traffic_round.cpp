#include "traffic/RoundSequence.hpp"
#include "missions/PassReservations.hpp"

#include <catch2/catch_test_macros.hpp>
#include <stdexcept>

namespace {
using namespace traffic;

TrafficSnapshot::Bases fleet() {
    TrafficSnapshot::Bases bases;
    for (std::size_t n = 0; n <= PassReservations::limit; ++n) {
        const auto id = std::to_string(n);
        bases.emplace(id, ProtectedRoute{id, id + "/0/s0", "floor", 3, {2, 4}, {6}, 1});
    }
    return bases;
}

// Реальные резервы одного прохода. Диспетчер и часы не нужны.
struct Round {
    TrafficSnapshot::Bases bases = fleet();
    TrafficSnapshot start{0, {}, bases, [](const auto&) { return nullptr; }};
    PassReservations changes{start};
    std::vector<std::string> events;
    std::size_t resume_count = 0;
    bool grant_in_plan = false;
    bool grant_in_rank = false;

    bool full() const { return changes.full(); }

    void grant() {
        auto next = changes.base(std::to_string(changes.count()));
        next.nodes.push_back(7);
        next.edges.push_back(8);
        changes.record(std::move(next), 2);
    }

    void resume() {
        events.emplace_back("resume");
        for (std::size_t n = 0; n < resume_count; ++n) grant();
    }
    void link() {
        events.emplace_back("link");
        REQUIRE(changes.count() == resume_count);
        if (resume_count) CHECK(changes.base("0").nodes.back() == 7);
    }
    void plan(std::size_t i) {
        events.emplace_back("plan" + std::to_string(i));
        REQUIRE_FALSE(full());
        if (grant_in_plan) grant();
    }
    void rank() {
        events.emplace_back("rank");
        if (grant_in_rank) grant();
    }
    void resolve() { events.emplace_back("resolve"); }
};
} // namespace

TEST_CASE("Resume precedes linked approaches and ranking precedes wait resolution", "[traffic-round]") {
    Round round;
    round.resume_count = 1;
    round.grant_in_plan = true;
    CHECK(run_round(round, 2) == RoundResult::Complete);
    CHECK(round.events == std::vector<std::string>{"resume", "link", "plan0", "plan1", "rank", "resolve"});
    CHECK(round.changes.count() == 3);
    CHECK(round.start.base("0").nodes.back() == 4);
}

TEST_CASE("No candidates still processes saved turns and resolves waits", "[traffic-round]") {
    Round round;
    CHECK(run_round(round, 0) == RoundResult::Complete);
    CHECK(round.events == std::vector<std::string>{"resume", "link", "rank", "resolve"});
}

TEST_CASE("The last reservation ends the pass at the stage that used it", "[traffic-round]") {
    Round round;
    round.resume_count = PassReservations::limit - 1;
    std::vector<std::string> expected;
    SECTION("saved turn") {
        ++round.resume_count;
        expected = {"resume"};
    }
    SECTION("first proposal fills the budget") {
        round.grant_in_plan = true;
        expected = {"resume", "link", "plan0"};
    }
    SECTION("ranked grant") {
        round.grant_in_rank = true;
        expected = {"resume", "link", "plan0", "plan1", "rank"};
    }
    CHECK(run_round(round, 2) == RoundResult::Full);
    CHECK(round.full());
    CHECK(round.events == expected);
}

TEST_CASE("Candidate count is independent of the grant budget", "[traffic-round]") {
    Round round;
    const auto count = PassReservations::limit + 3;
    CHECK(run_round(round, count) == RoundResult::Complete);
    CHECK(round.events.size() == count + 4);
    CHECK(round.changes.count() == 0);
}

TEST_CASE("A failed calculation returns control to the traffic loop immediately", "[traffic-round]") {
    struct Fault : Round {
        void plan(std::size_t) { throw std::logic_error("invalid route"); }
    } round;
    CHECK_THROWS_AS((void)run_round(round, 1), std::logic_error);
    CHECK(round.events == std::vector<std::string>{"resume", "link"});
}
