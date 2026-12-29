#include "../support/PbsFixture.hpp"
#include "coordination/Selection.hpp"

#include <catch2/catch_test_macros.hpp>
#include <array>

namespace traffic_planning_core::test {
namespace {

using namespace std::chrono_literals;
using namespace coordination;

Route loop() {
    auto route = std::make_shared<RouteEstimate>();
    route->nodes = {"A", "B", "A", "B"};
    route->edges = {"ab", "ba", "ab"};
    auto& schedule = route->schedule.emplace();
    schedule.start_visit = 4;
    for (int i = 0; i < 7; ++i) {
        const auto visit = static_cast<std::size_t>(4 + (i + 1) / 2);
        schedule.reservations.push_back({location(0, 0, visit), TimeWindow{i * 1s, (i + 1) * 1s}});
    }
    return route;
}

Route stop(double x, Milliseconds begin) {
    auto route = std::make_shared<RouteEstimate>();
    route->nodes = {"stop"};
    route->schedule.emplace().reservations.push_back({location(x), TimeWindow{begin, begin + 2s}});
    return route;
}

std::optional<PassageOrder> first_in_full_graph(const Paths& paths) {
    std::optional<PassageOrder> result;
    auto earliest = Milliseconds::max();
    for (const auto& pair : conflicts_on_paths(paths)) {
        const auto start = std::max(reservation_at(paths, pair.before)->interval->begin,
                                    reservation_at(paths, pair.after)->interval->begin);
        if (start >= earliest) continue;
        result = pair;
        earliest = start;
    }
    return result;
}

TEST_CASE("Replanning preserves other conflicts and keeps sibling branches independent", "[pbs][order]") {
    Branch root{{{"A", stop(0, 0s)}, {"B", stop(0, 0s)}, {"C", stop(10, 1s)}, {"D", stop(10, 1s)}}};
    const PassageOrder ab{{"A", 0, false, "stop"}, {"B", 0, false, "stop"}};
    const PassageOrder cd{{"C", 0, false, "stop"}, {"D", 0, false, "stop"}};
    REQUIRE(first_conflict(root) == ab);
    auto wait = root;
    auto detour = root;

    wait.paths["B"] = stop(0, 2s);
    CHECK(first_conflict(wait) == cd);
    wait.paths["B"] = stop(0, 1s);
    CHECK(first_conflict(wait) == ab);

    detour.paths["A"] = stop(10, 1s);
    CHECK(first_conflict(detour) == PassageOrder{ab.before, cd.before});
    detour.paths["C"] = stop(20, 1s);
    detour.paths["D"] = stop(30, 1s);
    CHECK_FALSE(first_conflict(detour));
    detour.paths["C"] = stop(0, 0s);
    detour.paths["B"] = stop(0, 1s);
    CHECK(first_conflict(detour) == PassageOrder{ab.after, cd.before});
    detour.paths.erase("C");
    CHECK_FALSE(first_conflict(detour));
    CHECK(first_conflict(root) == ab);
}

TEST_CASE("Every single schedule replacement agrees with a full graph of five robots", "[pbs][order]") {
    const std::array routes{stop(0, 0s), stop(0, 1s), stop(0, 2s), stop(10, 0s)};
    const std::array ids{"A", "B", "C", "D", "E"};
    for (unsigned variant = 0; variant < 1024; ++variant) {
        Branch root;
        auto choices = variant;
        for (auto id : ids) {
            root.paths.emplace(id, routes[choices % routes.size()]);
            choices /= routes.size();
        }
        CAPTURE(variant);
        REQUIRE(first_conflict(root) == first_in_full_graph(root.paths));
        for (auto id : ids) {
            CAPTURE(id);
            for (const auto& replacement : routes) {
                if (replacement == root.paths.at(id)) continue;
                auto child = root;
                child.paths.at(id) = replacement;
                REQUIRE(first_conflict(child) == first_in_full_graph(child.paths));
            }
        }
    }
}

TEST_CASE("Opposite precedence at later visits is valid unless the event chain closes", "[pbs][order]") {
    const Passage r1_first{"R1", 5, true, "ab"};
    const Passage r2_first{"R2", 5, true, "ab"};
    const Passage r1_last{"R1", 7, true, "ab"};
    const Passage r2_last{"R2", 7, true, "ab"};
    Branch branch{{{"R1", loop()}, {"R2", loop()}}, {{r1_first, r2_first}, {r2_last, r1_last}}};
    CHECK_FALSE(cyclic(branch.paths, branch.orders));
    branch.orders = {{r1_last, r2_first}, {r2_last, r1_first}};
    CHECK(cyclic(branch.paths, branch.orders));
    branch.orders[1].before.element_id = "detour";
    CHECK_FALSE(active(branch.paths, branch.orders[1]));
    CHECK_FALSE(cyclic(branch.paths, branch.orders));
}

TEST_CASE("An incoming lane precedes the node even when they share the visit number", "[pbs][order]") {
    const Passage entry{"R1", 5, true, "ab"};
    const Passage arrival{"R1", 5, false, "B"};
    const Passage cross{"R2", 5, true, "ab"};
    Branch branch{{{"R1", loop()}, {"R2", loop()}}, {{arrival, cross}, {cross, entry}}};
    CHECK(cyclic(branch.paths, branch.orders));
    branch.orders = {{entry, cross}, {cross, arrival}};
    CHECK_FALSE(cyclic(branch.paths, branch.orders));
    CHECK_FALSE(satisfied(branch.paths, branch.orders[0]));
    CHECK(satisfied(branch.paths, branch.orders[1]));
}

TEST_CASE("A precedence limit follows one resource at one specific visit", "[pbs][order]") {
    ReservationTable table;
    PlannedReservation leader{location(0), TimeWindow{2s, 5s}};
    const reservations::PassageLimit limit{7, NodeUse{"A"}, leader};
    const reservations::Calendar calendar(table, "R2", 1s, {&limit, 1});
    auto visit = location(0, 0, 7);
    visit.resources.emplace_back(NodeUse{"A"});
    CHECK(calendar.availability(visit).free == std::vector<TimeWindow>{{5s}});
    leader.interval.reset();
    CHECK(calendar.availability(visit).free.empty());
    leader.interval = TimeWindow{2s};
    CHECK(calendar.availability(visit).free.empty());
    visit.visit = 5;
    CHECK(calendar.availability(visit).free == std::vector<TimeWindow>{{1s}});
    visit.visit = 7;
    visit.resources = {NodeUse{"B"}};
    CHECK(calendar.availability(visit).free == std::vector<TimeWindow>{{1s}});
    visit.resources = {NodeUse{"A"}};
    leader.space = location(100);
    CHECK(calendar.availability(visit).free == std::vector<TimeWindow>{{1s}});
}

TEST_CASE("Group losses rank by sum and then by the largest individual loss", "[pbs][selection]") {
    CHECK(better(GroupCost{8s, 8s}, GroupCost{10s, 4s}));
    CHECK(better(GroupCost{8s, 4s}, GroupCost{8s, 8s}));
    CHECK_FALSE(better(GroupCost{8s, 8s}, GroupCost{8s, 8s}));
    CHECK(better(GroupCost{8s, 4s, 8s, 5., 100.}, GroupCost{8s, 5s}));
    CHECK(better(GroupCost{8s, 4s, 8s, 5., 0.}, GroupCost{8s, 4s, 0s, 0., 1.}));
    CHECK(better(GroupCost{8s, 4s, 8s, 2.}, GroupCost{8s, 4s, 0s, 3.}));
}

TEST_CASE("Returning to the same maneuver cannot bypass its closing time", "[pbs][maneuver]") {
    ReservationTable table;
    const PlannedReservation leader{location(0), TimeWindow{2s, 5s}};
    const reservations::PassageLimit limit{7, NodeUse{"A"}, leader, true};
    const reservations::Calendar calendar(table, "R2", 1s, {&limit, 1});
    auto visit = location(0, 0, 6);
    visit.resources.emplace_back(NodeUse{"A"});
    CHECK(calendar.availability(visit).free == std::vector<TimeWindow>{{1s}});
    visit.visit = 9;
    CHECK(calendar.availability(visit).free == std::vector<TimeWindow>{{5s}});
    visit.resources = {NodeUse{"bay"}};
    CHECK(calendar.availability(visit).free == std::vector<TimeWindow>{{1s}});
}

TEST_CASE("One second is the inclusive retention threshold for the entire group", "[pbs][selection]") {
    const auto margin = GroupSearchOptions{}.switch_margin;
    REQUIRE(margin == 1s);
    const GroupCost current{8s, 8s};
    CHECK(keep_route(current, GroupCost{7600ms, 4s}, margin));
    CHECK(keep_route(current, GroupCost{7s, 4s}, margin));
    CHECK_FALSE(keep_route(current, GroupCost{6999ms, 4s}, margin));
    CHECK_FALSE(keep_route(current, GroupCost{6s, 4s}, margin));
}

TEST_CASE("An unrepresentable group loss never wraps to a winning score", "[pbs][selection]") {
    const auto fleet = pbs_crossing();
    const auto estimate = [](Milliseconds arrival) {
        auto result = std::make_shared<RouteEstimate>();
        result->schedule.emplace().visits.push_back({arrival});
        return result;
    };
    Starts starts;
    Paths paths;
    for (std::size_t i = 0; i < 2; ++i) {
        const auto& robot = fleet.snapshot.robots[i];
        const Job job{fleet.snapshot.movements[i], robot, nullptr};
        starts.emplace(robot.robot_id, StartRoutes{job, estimate(0ms)});
        paths.emplace(robot.robot_id, estimate(Milliseconds::max() - 1ms));
    }
    CHECK(evaluate_cost(paths, starts) == std::unexpected(PlanningError::RouteOutOfRange));
}

} // namespace
} // namespace traffic_planning_core::test
