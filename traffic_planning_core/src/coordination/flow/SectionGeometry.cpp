#include "coordination/flow/SectionGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace traffic_planning_core::flow {
namespace {

double along(Point point, double heading) {
    return point.x * std::cos(heading) + point.y * std::sin(heading);
}

} // namespace

SectionGeometry::SectionGeometry(const TransportNetwork& graph, const TrafficSection& section) {
    double offset = 0;
    for (const auto& link : section.lanes) {
        const auto& lane = graph.lanes.at(link.lane);
        const auto& edge = graph.edges.at(lane.edges.front());
        auto shape = edge.edge.shape;
        if (edge.along_lane != link.forward) std::ranges::reverse(shape);
        auto from = graph.nodes.at(link.forward ? lane.from : lane.to).point.position;
        shape.push_back(graph.nodes.at(link.forward ? lane.to : lane.from).point.position);
        for (const auto to : shape) {
            const auto length = std::hypot(to.x - from.x, to.y - from.y);
            segments_.push_back({from, to, offset, length, std::atan2(to.y - from.y, to.x - from.x)});
            offset += length;
            from = to;
        }
    }
}

std::optional<Projection> SectionGeometry::extent(const OccupiedArea& area) const {
    std::optional<Projection> result;
    for (const auto& segment : segments_) {
        const auto normal = segment.heading + std::numbers::pi / 2;
        const auto lateral = area.project(normal);
        const auto center = along(segment.from, normal);
        if (lateral.minimum > center || lateral.maximum < center) continue;
        const auto span = area.project(segment.heading);
        const auto origin = along(segment.from, segment.heading);
        const auto begin = std::max(0., span.minimum - origin);
        const auto end = std::min(segment.length_m, span.maximum - origin);
        if (begin > end) continue;
        if (!result) result = Projection{segment.start_m + begin, segment.start_m + end};
        else result->maximum = segment.start_m + end;
    }
    return result;
}

bool SectionGeometry::touches(const OccupiedArea& area) const {
    return std::ranges::any_of(segments_, [&](const auto& part) { return area.touches({part.from, part.to}); });
}

} // namespace traffic_planning_core::flow
