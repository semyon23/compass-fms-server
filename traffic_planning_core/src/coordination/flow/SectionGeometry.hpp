#pragma once

#include "traffic_planning_core/model/TransportNetwork.hpp"
#include "traffic_planning_core/model/Geometry.hpp"

namespace traffic_planning_core::flow {

class SectionGeometry {
public:
    SectionGeometry(const TransportNetwork& graph, const TrafficSection& section);

    // Интервал по длине ломаной. В сложном повороте объединяем все задетые звенья.
    std::optional<Projection> extent(const OccupiedArea& area) const;
    bool touches(const OccupiedArea& area) const;
    std::optional<double> loop_length() const { return loop_length_; }

private:
    struct Segment {
        Point from;
        Point to;
        double start_m;
        double length_m;
        double heading;
    };
    std::vector<Segment> segments_;
    std::optional<double> loop_length_{};
};

} // namespace traffic_planning_core::flow
