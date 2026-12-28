#pragma once

#include "ReservationFixture.hpp"

namespace traffic_planning_core::test {

inline std::string point_name(int index) { return std::string(1, static_cast<char>('A' + index)); }

inline std::string leg_name(int from, int to) { return point_name(from) + point_name(to); }

inline NetworkDefinition corridor(bool side = false) {
    NetworkDefinition map;
    SectionDefinition main{"main", {}, TrafficMode::SameDirection};
    for (int i = 0; i <= 11; ++i) {
        map.nodes.push_back({point_name(i), {3. * i, 0}});
        if (!i) continue;
        map.edges.push_back({leg_name(i - 1, i), point_name(i - 1), point_name(i)});
        map.edges.push_back({leg_name(i, i - 1), point_name(i), point_name(i - 1)});
        if (i <= 10) main.edges.push_back(leg_name(i - 1, i));
    }
    if (side) {
        map.nodes.push_back({"X", {9, -5}});
        map.edges.push_back({"XD", "X", "D"});
        map.edges.push_back({"DX", "D", "X"});
    }
    map.sections.push_back(std::move(main));
    return map;
}

struct FlowFixture : ReservationFixture {
    explicit FlowFixture(NetworkDefinition map = corridor()) : ReservationFixture(std::move(map), 0) {}

    void route(std::string id, int start, int end, std::size_t base = 1) {
        const auto increment = start < end ? 1 : -1;
        std::vector<std::string> path;
        for (auto i = start; i != end; i += increment) path.push_back(leg_name(i, i + increment));
        set_path(std::move(id), point_name(start), std::move(path), base);
    }

    void chain(int count) {
        for (int i = 0; i < count; ++i) route("R" + std::to_string(i + 1), 2 * (count - i - 1), 10);
    }

    void tick(Milliseconds now) {
        snapshot.now = now;
        for (auto& path : snapshot.executions) {
            if (!path.observation) continue;
            ++path.observation->sequence;
            path.observation->observed_at = now;
        }
    }

    void moving(std::size_t i, double x, double speed) {
        auto& current = snapshot.executions.at(i);
        auto& pose = *current.observation;
        pose.position = Point{x, 0};
        pose.edge_id = current.edges.at(pose.visit);
        pose.speed_mps = speed;
        pose.status = MotionStatus::Moving;
    }

    FlowReview flow() const { return plan().value().flow; }
    SectionFlow main() const { return flow().sections.at(0); }
    FlowLimit limit(const std::string& id) const { return flow().limits.at(id); }
};

} // namespace traffic_planning_core::test
