#pragma once

#include "ReservationFixture.hpp"
#include "routing/Sipp.hpp"

namespace traffic_planning_core::test {

struct SippFixture : ReservationFixture {
    ReservationTable obstacles;

    explicit SippFixture(NetworkDefinition map = timed_path()) : ReservationFixture(std::move(map), 0) {
        snapshot.now = Milliseconds{};
        sample().observed_at = snapshot.now;
    }

    void block(ReservationSpace space, TimeWindow interval, const std::string& owner = "R2") {
        auto& records = obstacles.robots[owner];
        records.unbounded = false;
        records.planned.push_back({std::move(space), interval});
    }

    void block_lane(const std::string& edge, TimeWindow interval, const std::string& owner = "R2") {
        auto space = location(100, 100);
        space.resources.emplace_back(LaneUse{environment.network().edges.at(edge).lane});
        block(std::move(space), interval, owner);
    }

    void block_node(const std::string& node, TimeWindow interval) {
        auto space = location(100, 100);
        space.resources.emplace_back(NodeUse{node});
        block(std::move(space), interval);
    }

    auto search(const std::string& goal = "D", Milliseconds deadline = Milliseconds{60000},
                std::optional<std::size_t> limit = {}, std::optional<Milliseconds> allowance = {}) {
        const auto& graph = environment.network();
        const StopContext idle;
        const auto& surroundings = snapshot.executions.empty() ? idle : context();
        const auto tolerance = snapshot.executions.empty() ? 0. : execution().stop_margin_m();
        auto space = routing::robot_space(graph, robot(), &environment.profiles().at("fork"), tolerance).value();
        routing::set_goals(space, goal).value();
        const auto pose = Pose{graph.nodes.at(robot().node_id).point.position, *robot().geometry->heading_rad};
        const auto area = space.stop_area(graph.nodes.at(robot().node_id).point, pose.heading_rad).value();
        const routing::TimedStart start{robot().node_id, pose, robot().incoming_edge_id, 0, snapshot.now, surroundings,
                                        area, tolerance};
        const reservations::Resources resources(graph, snapshot);
        const reservations::Calendar calendar(obstacles, "R1", snapshot.now);
        routing::SearchBudget budget(limit);
        return routing::sipp({space, resources, calendar, start, goal, deadline, {}, {}, allowance}, budget);
    }

    auto search_with_wait(Milliseconds allowance, const std::string& goal = "D") {
        const auto window = RoutingWindow::for_route(allowance);
        return search(goal, window.latest_arrival, {}, window.waiting_allowance);
    }

    auto probe(std::string goal = "D", Milliseconds deadline = Milliseconds{60000},
               std::optional<std::size_t> limit = {}) const {
        RoutingWindow timing{deadline};
        if (snapshot.robots.front().stationary) timing.idle_surroundings.emplace();
        return planner.evaluate_route({environment, snapshot, state, limit}, {"probe", "R1", std::move(goal), timing});
    }
};

inline NetworkDefinition detour() {
    return {.nodes = {{"A", {0, 0}}, {"B", {3, 0}}, {"C", {0, 2}}, {"D", {6, 0}}},
            .edges = {{"ab", "A", "B"}, {"bd", "B", "D"}, {"ac", "A", "C"},
                      {"cd", "C", "D", {{6, 2}}}}};
}

} // namespace traffic_planning_core::test
