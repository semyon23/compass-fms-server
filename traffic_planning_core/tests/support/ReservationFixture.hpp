#pragma once

#include "MotionFixture.hpp"

namespace traffic_planning_core::test {

inline ReservationSpace location(double x, double y = 0, std::size_t visit = 0) {
    return {visit, occupy(make_footprint(vehicle(), empty_robot()).value(), {{x, y}, 0}).value()};
}

inline bool uses(const ReservationSpace& space, const ResourceUse& resource) {
    return std::ranges::find(space.resources, resource) != space.resources.end();
}

struct ReservationFixture : MotionFixture {
    using MotionFixture::MotionFixture;

    ReservationTable table() const { return plan().value().reservations; }
    RobotReservations records() const { return table().robots.at("R1"); }

    void advance(Milliseconds time) {
        snapshot.now = time;
        ++sample().sequence;
        sample().observed_at = time;
    }

    void at_node(std::size_t visit) {
        const auto& graph = environment.network();
        auto& current = sample();
        current.visit = visit;
        current.node_id = robot().node_id = visit == 0 ? execution().origin
            : graph.edges.at(execution().edges[visit - 1]).edge.to;
        current.edge_id.reset();
        current.position.reset();
        current.speed_mps = 0.;
        current.status = MotionStatus::Ready;
    }

    void report_origin_positions() {
        for (auto& path : snapshot.executions) {
            path.observation->position = environment.network().nodes.at(path.origin).point.position;
        }
    }

    void add_idle(std::string id, std::string node, Point point) {
        snapshot.robots.push_back({std::move(id), std::move(node), 1, {}, {}, empty_robot(),
                                   StationaryObservation{10, snapshot.now, Milliseconds{500}, point}});
    }

    void set_path(std::string id, std::string node, std::vector<std::string> edges, std::size_t end) {
        auto other = execution();
        other.id.robot_id = id;
        other.edges = std::move(edges);
        other.base_end = end;
        other.origin = node;
        other.observation = MotionObservation{other.id, 10, snapshot.now, 0, node, {}, {}, 0.,
                                              MotionStatus::Ready, true, true};
        RobotState state{id, node, 1, {}, {}, empty_robot()};
        if (id == "R1") {
            robot() = std::move(state);
            execution() = std::move(other);
        } else {
            snapshot.robots.push_back(std::move(state));
            snapshot.executions.push_back(std::move(other));
        }
    }
};

} // namespace traffic_planning_core::test
